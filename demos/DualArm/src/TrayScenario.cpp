// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TrayScenario.hpp"

#include "TraySkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace dual_arm
{

//! Gap between the cup and the bottom face of the tray to grasp it: the
//! weld holds it as it is (m).
static constexpr double CONTACT = 0.005;
//! The tray goes up, and back down, by this much: clear of the rails (m).
static constexpr double LIFT = 0.05;
//! The cup goes down after the release (m).
static constexpr double RETREAT = 0.04;
//! Force of the drill on the tray, felt by its force sensor (N).
static constexpr double DRILL_FORCE = 5.0;
//! Speed of the drill along its path on the tray (m/s).
static constexpr double DRILL_SPEED = 0.06;
//! Name of the path of the drill among the trajectories of the scenario.
static constexpr char const* DRILL_PATH = "drill";
//! Times of the smooth moves (s): slow enough for the glasses.
static constexpr double APPROACH_TIME = 2.5;
static constexpr double REACH_TIME = 1.0;
static constexpr double RAISE_TIME = 2.0;
static constexpr double CARRY_TIME = 20.0;
static constexpr double LOWER_TIME = 2.0;
static constexpr double RETREAT_TIME = 1.0;
//! Joint servo gains of the arms: stiff enough to carry the tray and its
//! glasses (0.7 kg) without sagging (the gravity compensation of the drive
//! does not know the payload).
static constexpr double STIFF_KP = 800.0;
static constexpr double STIFF_KD = 50.0;

// -----------------------------------------------------------------------------
//! Adds a skill of one arm that serves every object: @p_name is a pattern.
static void addSkill(robotik::SkillScheduler& p_skills,
                     robotik::Robot const& p_robot,
                     std::string const& p_name,
                     robotik::ResourceId p_resource,
                     robotik::SkillMaker p_maker)
{
    p_skills.add({ .name = p_robot.id() + "." + p_name,
                   .resources = { { p_resource } },
                   .priority = robotik::priority::TASK,
                   .robot = p_robot.id() },
                 std::move(p_maker));
}

// -----------------------------------------------------------------------------
//! @return The resource of the joints of an arm.
static robotik::ResourceId armOf(robotik::Robot const& p_robot)
{
    robotik::ActuatorSet const& actuators = p_robot.actuators();
    return actuators.requireFirstResource<robotik::JointGroup>();
}

// -----------------------------------------------------------------------------
void TrayScenario::setup(robotik::Simulation& p_simulation)
{
    for (robotik::EntityDesc const& entity :
         p_simulation.cell().desc().entities)
    {
        if (entity.kind == "tray")
        {
            m_trays.push_back(entity.id);
        }
        for (std::string const& workpiece : entity.touches)
        {
            m_touches.push_back({ entity.id, workpiece });
        }
    }
    // An arm with a cup carries; an arm without one drills.
    for (std::unique_ptr<robotik::RobotRuntime> const& runtime :
         p_simulation.cell().runtimes())
    {
        robotik::Robot& robot = runtime->robot();
        robotik::JointSet& joints = robot.joints();
        for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
        {
            joints.gains(id).kp = STIFF_KP;
            joints.gains(id).kd = STIFF_KD;
        }
        if (robotik::findGripper(robot) != nullptr)
        {
            addCarrierSkills(p_simulation.mission().skills(), robot);
        }
        else
        {
            addDrillSkills(p_simulation, robot);
        }
    }
    addPlanning(p_simulation.mission().planning());
}

// -----------------------------------------------------------------------------
void TrayScenario::addCarrierSkills(robotik::SkillScheduler& p_skills,
                                 robotik::Robot const& p_robot)
{
    using robotik::Args;
    using robotik::Length;
    using robotik::Seconds;
    using robotik::Vector3;

    robotik::ActuatorSet const& actuators = p_robot.actuators();
    robotik::ResourceId const arm = armOf(p_robot);
    robotik::ResourceId const cup =
        actuators.resource(*robotik::findGripper(p_robot));

    // The cup points up: it slides under the tray between the rails, at the
    // height it waits at, then rises to its bottom face.
    addSkill(p_skills,
             p_robot,
             "Approach(?tray)",
             arm,
             [](Args p_args)
             {
                 return std::make_unique<PathSkill>(p_args[0],
                                                    Seconds(APPROACH_TIME));
             });
    addSkill(p_skills,
             p_robot,
             "Reach(?tray)",
             arm,
             [](Args p_args)
             {
                 return std::make_unique<PathSkill>(
                     p_args[0], Length(CONTACT), Seconds(REACH_TIME));
             });
    addSkill(p_skills,
             p_robot,
             "Carry(?pad)",
             arm,
             [](Args p_args)
             {
                 return std::make_unique<PathSkill>(p_args[0],
                                                    Seconds(CARRY_TIME));
             });
    addSkill(p_skills,
             p_robot,
             "Grasp(?tray)",
             cup,
             [](Args p_args)
             { return std::make_unique<robotik::GraspSkill>(p_args[0]); });
    // Straight up or down, whatever the tray.
    for (auto const& [name, height, time] :
         { std::tuple{ "Raise", LIFT, RAISE_TIME },
           std::tuple{ "Lower", -LIFT, LOWER_TIME },
           std::tuple{ "Retreat", -RETREAT, RETREAT_TIME } })
    {
        p_skills.add<PathSkill>({ .name = p_robot.id() + "." + name,
                                  .resources = { { arm } },
                                  .priority = robotik::priority::TASK,
                                  .robot = p_robot.id() },
                                Vector3(0.0, 0.0, height),
                                Seconds(time));
    }
    p_skills.add<robotik::ReleaseSkill>({ .name = p_robot.id() + ".Release",
                                          .resources = { { cup } },
                                          .priority = robotik::priority::TASK,
                                          .robot = p_robot.id() });
}

// -----------------------------------------------------------------------------
void TrayScenario::addDrillSkills(robotik::Simulation& p_simulation,
                                  robotik::Robot const& p_robot)
{
    // The path is a trajectory of the scenario, drawn in the frame of the tray.
    auto const& trajectories = p_simulation.mission().spec().trajectories;
    auto const found = trajectories.find(DRILL_PATH);
    if (found == trajectories.end())
    {
        throw std::runtime_error(
            std::string("the scenario has no trajectory '") + DRILL_PATH + "'");
    }
    auto const* drawn =
        std::get_if<robotik::CartesianTrajectory>(&found->second);
    if (drawn == nullptr)
    {
        throw std::runtime_error(std::string("the trajectory '") + DRILL_PATH +
                                 "' is not cartesian");
    }
    std::vector<robotik::Vector3> path;
    for (robotik::CartesianWaypoint const& point : drawn->waypoints)
    {
        path.push_back(point.pose.position);
    }
    addSkill(p_simulation.mission().skills(),
             p_robot,
             "Trace(?tray)",
             armOf(p_robot),
             [path = std::move(path)](robotik::Args p_args)
             {
                 return std::make_unique<TraceSkill>(
                     p_args[0],
                     path,
                     robotik::LinearVelocity(DRILL_SPEED),
                     robotik::Force(DRILL_FORCE));
             });
}

// -----------------------------------------------------------------------------
//! (above tray pad): an arm holds the tray over the pad.
static robotik::Truth isAbove(robotik::CellContext const& p_context,
                              robotik::Args p_args)
{
    robotik::WorldObject const* tray = p_context.beliefs.find(p_args[0]);
    robotik::WorldObject const* pad = p_context.beliefs.find(p_args[1]);
    if (tray == nullptr || pad == nullptr)
    {
        return robotik::Truth::Unknown;
    }
    return robotik::truth(
        robotik::isOver(*tray, *pad) &&
        robotik::observers::isHolding(p_context, p_args.first(1U)) ==
            robotik::Truth::True);
}

// -----------------------------------------------------------------------------
void TrayScenario::addPlanning(robotik::PlanningDomain& p_domain)
{
    using robotik::Args;
    using robotik::CellContext;

    // --- State, on the shared beliefs and what each arm measures -----------
    p_domain.observe("free", robotik::observers::isHandEmpty);
    p_domain.observe("holding", robotik::observers::isHolding);
    // Resting: not held, over the pad of a stand (the stands hold it up).
    p_domain.observe("rests", robotik::observers::isInside);
    p_domain.observe("above", isAbove);
    // A token of the plan: nothing to see outside of a carry.
    p_domain.observe("in_motion",
                     [](CellContext const&, Args) noexcept { return false; });
    p_domain.observe("drilled",
                     [this](CellContext const&, Args p_args)
                     { return m_drilled.contains(p_args[0]); });

    // --- Actions, as skills of each robot ----------------------------------
    p_domain.bind("lift",
                  { "{0}.Approach({1})",
                    "{0}.Reach({1})",
                    "{0}.Grasp({1})",
                    "{0}.Raise" });
    p_domain.bind("carry", { "{0}.Carry({3})" });
    p_domain.bind("drill", { "{0}.Trace({1})" });
    p_domain.bind("set_down", { "{0}.Lower", "{0}.Release", "{0}.Retreat" });
}

// -----------------------------------------------------------------------------
void TrayScenario::reset(robotik::Simulation& /*p_simulation*/,
                         robotik::Seed /*p_seed*/)
{
    m_drilled.clear();
    m_overlap = 0.0;
    m_contact = 0.0;
}

// -----------------------------------------------------------------------------
void TrayScenario::observe(robotik::Simulation const& p_simulation,
                           robotik::Seconds p_dt)
{
    // A tray is drilled once the drill followed its whole path on it.
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    for (std::string const& tray : m_trays)
    {
        for (robotik::Robot const* robot : p_simulation.cell().robots())
        {
            robotik::SkillId const trace =
                skills.find(robot->id() + ".Trace(" + tray + ")");
            if (trace != robotik::NO_SKILL &&
                skills.state(trace) == robotik::SkillState::Succeeded)
            {
                m_drilled.insert(tray);
            }
        }
    }

    // A tool on its workpiece: ground truth, for the metric only.
    if (!p_simulation.mission().controllerStopped() &&
        std::ranges::any_of(m_touches,
                            [&](std::vector<std::string> const& p_pair)
                            {
                                return p_simulation
                                           .requireQuery("touching", p_pair)
                                           .value_or(0.0) > 0.5;
                            }))
    {
        m_contact += p_dt.value();
    }

    // Both arms busy: a skill of each robot is running.
    std::set<std::string, std::less<>> busy;
    for (robotik::SkillId id = 0; id < skills.size(); ++id)
    {
        if (!skills.description(id).robot.empty() &&
            skills.state(id) == robotik::SkillState::Running)
        {
            busy.insert(skills.description(id).robot);
        }
    }
    if (busy.size() >= 2U && !p_simulation.mission().controllerStopped())
    {
        m_overlap += p_dt.value();
    }
}

// -----------------------------------------------------------------------------
void TrayScenario::measure(robotik::Simulation const& /*p_simulation*/,
                           robotik::Metrics& p_metrics) const
{
    p_metrics.set("dual_arm.overlap", m_overlap);
    p_metrics.set("dual_arm.contact", m_contact);
}

} // namespace dual_arm
