// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TendingLogic.hpp"

#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <algorithm>

using namespace robotik::literals;

//! Angle of the base of the arm in front of each station, from its home.
static constexpr double STOCK_RAD = 1.2;
static constexpr double M1_RAD = 0.4;
static constexpr double M2_RAD = -0.4;
static constexpr double OUTPUT_RAD = -1.2;

// ****************************************************************************
//! Turns the base of the arm to a station in an exact time, from where it
//! is: a move with a part (Load, Transfer, Unload) or an empty move (Goto).
// ****************************************************************************
class SwingSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    SwingSkill(robotik::Radians p_target, robotik::Seconds p_duration)
        : m_target(p_target), m_duration(p_duration)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_started = false;
        m_elapsed = robotik::Seconds{};
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        robotik::JointSet& joints = p_context.robot.getJoints();
        if (!m_started)
        {
            m_base = joints.requireRevolute("joint1");
            m_from = joints.getPosition(m_base) - joints.getHome(m_base);
            m_started = true;
        }
        m_elapsed += p_dt;
        double const done =
            std::clamp(m_elapsed.value() / m_duration.value(), 0.0, 1.0);
        joints.moveTo(m_base,
                      joints.getHome(m_base) + m_from + (m_target - m_from) * done);
        // Finished when the time is over: the length of the run is what the
        // cell is measured on, not how fast the motor follows.
        return m_elapsed.value() >= m_duration.value() - 1e-9
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

private:

    robotik::Radians m_target;
    robotik::Seconds m_duration;
    robotik::Revolute m_base;
    robotik::Radians m_from{};
    robotik::Seconds m_elapsed{};
    bool m_started = false;
};

// ****************************************************************************
//! A machine of the cell working on one part for a fixed time.
// ****************************************************************************
class MachineSkill final: public robotik::CellSkill
{
public:

    // -----------------------------------------------------------------------------
    explicit MachineSkill(robotik::Seconds p_duration) : m_duration(p_duration)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = robotik::Seconds{};
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::CellContext&, robotik::Seconds p_dt) override
    {
        m_elapsed += p_dt;
        return m_elapsed.value() >= m_duration.value() - 1e-9
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

private:

    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

// -----------------------------------------------------------------------------
void TendingLogic::setup(robotik::Mission& p_mission,
                         robotik::SceneView* /*p_view*/)
{
    robotik::ConfigNode const& parameters = p_mission.getSpec().parameters;
    robotik::Seconds const u1 = robotik::require(parameters.quantity("u1", 10.0_s));
    robotik::Seconds const u2 = robotik::require(parameters.quantity("u2", 6.0_s));
    robotik::Seconds const move = robotik::require(parameters.quantity("move", 1.0_s));
    robotik::Seconds const handle =
        robotik::require(parameters.quantity("handle", 2.0_s));

    // A machine is a resource: the skills that load or unload it reserve
    // it, so that the chronometer sees the flow of the parts.
    robotik::ResourceManager& resources = p_mission.cell().getResources();
    (void)resources.add("m1");
    (void)resources.add("m2");
    auto const need = [&resources](std::initializer_list<char const*> p_names)
    {
        std::vector<robotik::ResourceRequirement> needs;
        for (char const* name : p_names)
        {
            needs.push_back(resources.require(name));
        }
        return needs;
    };

    robotik::SkillScheduler& skills = p_mission.skills();
    using R = robotik::Radians;
    skills.add<SwingSkill>({ .name = "Load", .resources = need({ "arm", "m1" }) },
                           R(M1_RAD), handle);
    skills.add<SwingSkill>(
        { .name = "Transfer", .resources = need({ "arm", "m1", "m2" }) },
        R(M2_RAD), handle);
    skills.add<SwingSkill>({ .name = "Unload", .resources = need({ "arm", "m2" }) },
                           R(OUTPUT_RAD), handle);
    skills.add<SwingSkill>({ .name = "Goto(stock)", .resources = need({ "arm" }) },
                           R(STOCK_RAD), move);
    skills.add<SwingSkill>({ .name = "Goto(m1)", .resources = need({ "arm" }) },
                           R(M1_RAD), move);
    skills.add<SwingSkill>({ .name = "Goto(m2)", .resources = need({ "arm" }) },
                           R(M2_RAD), move);
    skills.add<MachineSkill>({ .name = "Machine(m1)", .resources = need({ "m1" }) },
                             u1);
    skills.add<MachineSkill>({ .name = "Machine(m2)", .resources = need({ "m2" }) },
                             u2);
}

// -----------------------------------------------------------------------------
void TendingLogic::reset(robotik::Mission& /*p_mission*/, robotik::Seed /*p_seed*/)
{
    m_outputs.clear();
    m_read = 0U;
}

// -----------------------------------------------------------------------------
void TendingLogic::observe(robotik::Mission const& p_mission, robotik::Seconds)
{
    robotik::SkillScheduler const& skills = p_mission.skills();
    robotik::SkillId const unload = skills.find("Unload");
    std::span<robotik::SkillRun const> const trace = skills.trace();
    // The last phase may still run: read up to the one before.
    for (; m_read + 1U < trace.size(); ++m_read)
    {
        robotik::SkillRun const& run = trace[m_read];
        if (run.skill == unload && run.state == robotik::SkillState::Succeeded)
        {
            m_outputs.push_back(run.end.value());
        }
    }
}

// -----------------------------------------------------------------------------
void TendingLogic::measure(robotik::Mission const& /*p_mission*/,
                           robotik::Metrics& p_metrics) const
{
    p_metrics.set("tending.parts", static_cast<double>(m_outputs.size()));
    // Time between the two last parts: the cycle time once the cell runs
    // steadily.
    double const period = m_outputs.size() >= 2U
                              ? m_outputs.back() - m_outputs[m_outputs.size() - 2U]
                              : 0.0;
    p_metrics.set("tending.period", period);
}

// -----------------------------------------------------------------------------
void JobsLogic::setup(robotik::Mission& p_mission, robotik::SceneView* /*p_view*/)
{
    robotik::ConfigNode const& parameters = p_mission.getSpec().parameters;
    robotik::ResourceManager& resources = p_mission.cell().getResources();
    robotik::SkillScheduler& skills = p_mission.skills();
    // One skill per part and machine, as M1(J2): the machine is its resource.
    for (char const* machine : { "m1", "m2" })
    {
        (void)resources.add(machine);
        for (char const* job : { "j1", "j2", "j3" })
        {
            std::string const key = std::string(job) + "_" + machine;
            robotik::Seconds const duration =
                robotik::require(parameters.quantity(key, 1.0_s));
            std::string name = std::string("M") + machine[1] + "(J" + job[1] + ")";
            skills.add<MachineSkill>(
                { .name = std::move(name), .resources = { resources.require(machine) } },
                duration);
        }
    }
}

// -----------------------------------------------------------------------------
void JobsLogic::measure(robotik::Mission const& p_mission,
                        robotik::Metrics& p_metrics) const
{
    // The trace dates a run by its last update: the machine is free one
    // step later.
    double makespan = 0.0;
    for (robotik::SkillRun const& run : p_mission.skills().trace())
    {
        if (run.state == robotik::SkillState::Succeeded)
        {
            makespan = std::max(makespan, (run.end + p_mission.getCellContext().dt).value());
        }
    }
    p_metrics.set("tending.makespan", makespan);
}
