// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TendingScenario.hpp"

#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Cell/RoboticCell.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace robotik::literals;

//! The parts of the cell (worlds/tending.world.yaml).
static constexpr std::array<char const*, 6> PARTS = { "p1", "p2", "p3",
                                                      "p4", "p5", "p6" };
//! Speed of the output belt and of the doors of the machines (m/s).
static constexpr double BELT_SPEED = 0.12;
static constexpr double DOOR_SPEED = 0.8;

// -----------------------------------------------------------------------------
//! Where @p p_entity is, in the world frame (its parent is the world).
static robotik::Vector3 placeOf(compages::world::Entity p_entity)
{
    auto const at = p_entity.position();
    return { static_cast<double>(at.x), static_cast<double>(at.y),
             static_cast<double>(at.z) };
}

// -----------------------------------------------------------------------------
//! Moves @p p_entity toward @p p_goal by @p p_step at most.
static void approach(compages::world::Entity p_entity,
                     robotik::Vector3 const& p_goal,
                     double p_step)
{
    auto at = p_entity.position();
    robotik::Vector3 const from = placeOf(p_entity);
    robotik::Vector3 const left = p_goal - from;
    double const distance = left.norm();
    robotik::Vector3 const to =
        distance <= p_step ? p_goal : from + (p_step / distance) * left;
    at.x = static_cast<float>(to.x);
    at.y = static_cast<float>(to.y);
    at.z = static_cast<float>(to.z);
    p_entity.position(at);
}

// -----------------------------------------------------------------------------
//! The doors of M1 and M2: open in the body of the machine, closed over its
//! chamber.
static std::array<tending::Machine, 2> doorsOf(robotik::RoboticCell const& p_cell)
{
    std::array<tending::Machine, 2> machines;
    for (std::size_t i = 0U; i < machines.size(); ++i)
    {
        std::string const machine = i == 0U ? "m1" : "m2";
        tending::Machine& m = machines[i];
        m.door = machine + "_door";
        m.open = p_cell.requireDescribedPose(m.door).position;
        robotik::Vector3 const chamber = p_cell.requireDescribedPose(machine).position;
        m.closed = robotik::Vector3(chamber.x, chamber.y, m.open.z);
    }
    return machines;
}

// -----------------------------------------------------------------------------
//! Closes the door of a machine that works, opens the others.
static void moveDoors(robotik::RoboticCell& p_cell,
                      std::array<tending::Machine, 2> const& p_machines,
                      robotik::Seconds p_dt)
{
    for (tending::Machine const& machine : p_machines)
    {
        approach(p_cell.entity(machine.door),
                 machine.working ? machine.closed : machine.open,
                 DOOR_SPEED * p_dt.value());
    }
}

// -----------------------------------------------------------------------------
void TendingScenario::setup(robotik::SimulatedMission& p_mission)
{
    robotik::ConfigNode const& parameters = p_mission.getParameters();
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

    robotik::RoboticCell& cell = p_mission.cell();
    m_machines = doorsOf(cell);
    // The skills give smooth paths with exact durations: the motors follow
    // them at once (no slower reference), and stiffer.
    auto& arm = cell.requireRobot("arm");
    robotik::JointSet& joints = arm.getJoints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        robotik::JointGains& gains = joints.getGains(id);
        gains.speed_ratio = std::numeric_limits<double>::infinity();
        gains.kp = 400.0;
        gains.kd = 25.0;
    }
    m_slots.clear();
    for (char const* part : PARTS)
    {
        m_slots.push_back(cell.requireDescribedPose(part).position);
    }

    std::vector<std::string> const parts(PARTS.begin(), PARTS.end());
    robotik::SkillScheduler& skills = p_mission.skills();
    // All three transfers use the same cup for the life of this cell.
    auto* cup = arm.getActuators().findFirst<robotik::VacuumGripper>();
    using tending::CarrySkill;
    using tending::GotoSkill;
    auto const transfer = [&](char const* p_name,
                              char const* p_from,
                              char const* p_to,
                              std::initializer_list<char const*> p_resources)
    {
        skills.add<CarrySkill>({ .name = p_name, .resources = need(p_resources) },
                               cup, std::string(p_from), std::string(p_to), parts, handle);
    };
    transfer("Load", "stock", "m1", { "arm", "gripper", "m1" });
    transfer("Transfer", "m1", "m2", { "arm", "gripper", "m1", "m2" });
    transfer("Unload", "m2", "output", { "arm", "gripper", "m2" });

    // Empty moves reserve only the arm, so both machines can keep working.
    for (std::string const station : { "stock", "m1", "m2" })
    {
        skills.add<GotoSkill>({ .name = "Goto(" + station + ")",
                                .resources = need({ "arm" }) },
                              station, move);
    }
    skills.add<tending::MachineSkill>(
        { .name = "Machine(m1)", .resources = need({ "m1" }) }, m_machines[0], u1);
    skills.add<tending::MachineSkill>(
        { .name = "Machine(m2)", .resources = need({ "m2" }) }, m_machines[1], u2);
}

// -----------------------------------------------------------------------------
void TendingScenario::simulate(robotik::RoboticCell& p_cell, robotik::Seconds p_dt)
{
    moveDoors(p_cell, m_machines, p_dt);
    runBelt(p_cell, p_dt);
}

// -----------------------------------------------------------------------------
void TendingScenario::runBelt(robotik::RoboticCell& p_cell, robotik::Seconds p_dt)
{
    // The belt starts under the output place and runs along its length.
    robotik::Vector3 const start = p_cell.requireDescribedPose("output").position;
    compages::world::Entity const belt = p_cell.entity("belt");
    robotik::ecs::Shape const& shape = belt.get<robotik::ecs::Shape>();
    robotik::Vector3 const middle = p_cell.requireDescribedPose("belt").position;
    double const top = middle.z + 0.5 * shape.size[2].value();
    double const end_y = middle.y +
        std::copysign(0.5 * shape.size[1].value() - 0.04, middle.y - start.y);

    robotik::VacuumGripper const* cup =
        p_cell.requireRobot("arm").getActuators().findFirst<robotik::VacuumGripper>();
    compages::world::EntityId const held =
        cup != nullptr ? p_cell.held(*cup) : compages::world::EntityId{};

    // A part let go on the output place goes on the belt.
    for (char const* id : PARTS)
    {
        compages::world::Entity part = p_cell.entity(id);
        robotik::Vector3 const at = placeOf(part);
        if (part.id() != held && std::abs(at.x - start.x) < 0.05 &&
            std::abs(at.y - start.y) < 0.05 &&
            std::ranges::find(m_on_belt, id) == m_on_belt.end())
        {
            m_on_belt.emplace_back(id);
            ++m_delivered;
        }
    }
    // The belt carries them to its end; there an operator puts each one
    // back in a free place of the stock.
    double const step = BELT_SPEED * p_dt.value();
    for (auto it = m_on_belt.begin(); it != m_on_belt.end();)
    {
        compages::world::Entity part = p_cell.entity(*it);
        double const half = 0.5 * part.get<robotik::ecs::Shape>().size[2].value();
        robotik::Vector3 const goal(start.x, end_y, top + half);
        if ((placeOf(part) - goal).norm() > 1e-6)
        {
            approach(part, goal, step);
            ++it;
            continue;
        }
        auto const free = std::ranges::find_if(
            m_slots,
            [&p_cell](robotik::Vector3 const& p_slot)
            {
                return std::ranges::none_of(
                    PARTS,
                    [&](char const* p_id)
                    {
                        robotik::Vector3 const q = placeOf(p_cell.entity(p_id));
                        return std::hypot(q.x - p_slot.x, q.y - p_slot.y) < 0.02;
                    });
            });
        if (free == m_slots.end())
        {
            ++it;
            continue;
        }
        approach(part, *free, 1e9);
        it = m_on_belt.erase(it);
    }
}

// -----------------------------------------------------------------------------
void TendingScenario::reset(robotik::SimulatedMission& /*p_mission*/,
                         robotik::Seed /*p_seed*/)
{
    m_outputs.clear();
    m_read = 0U;
    m_delivered = 0U;
    m_on_belt.clear();
    for (tending::Machine& machine : m_machines)
    {
        machine.working = false;
    }
}

// -----------------------------------------------------------------------------
void TendingScenario::observe(robotik::SimulatedMission const& p_mission,
                           robotik::Seconds)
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
void TendingScenario::measure(robotik::SimulatedMission const& /*p_mission*/,
                           robotik::Metrics& p_metrics) const
{
    p_metrics.set("tending.parts", static_cast<double>(m_outputs.size()));
    p_metrics.set("tending.delivered", static_cast<double>(m_delivered));
    // Time between the two last parts: the cycle time once the cell runs
    // steadily.
    double const period = m_outputs.size() >= 2U
                              ? m_outputs.back() - m_outputs[m_outputs.size() - 2U]
                              : 0.0;
    p_metrics.set("tending.period", period);
}

// -----------------------------------------------------------------------------
void JobsScenario::setup(robotik::SimulatedMission& p_mission)
{
    robotik::ConfigNode const& parameters = p_mission.getParameters();
    robotik::ResourceManager& resources = p_mission.cell().getResources();
    robotik::SkillScheduler& skills = p_mission.skills();
    m_machines = doorsOf(p_mission.cell());
    // One skill per part and machine, as M1(J2): the machine is its resource.
    for (std::size_t m = 0U; m < m_machines.size(); ++m)
    {
        char const* const machine = m == 0U ? "m1" : "m2";
        (void)resources.add(machine);
        for (char const* job : { "j1", "j2", "j3" })
        {
            std::string const key = std::string(job) + "_" + machine;
            robotik::Seconds const duration =
                robotik::require(parameters.quantity(key, 1.0_s));
            std::string name = std::string("M") + machine[1] + "(J" + job[1] + ")";
            skills.add<tending::MachineSkill>(
                { .name = std::move(name), .resources = { resources.require(machine) } },
                m_machines[m],
                duration);
        }
    }
}

// -----------------------------------------------------------------------------
void JobsScenario::simulate(robotik::RoboticCell& p_cell, robotik::Seconds p_dt)
{
    moveDoors(p_cell, m_machines, p_dt);
}

// -----------------------------------------------------------------------------
void JobsScenario::measure(robotik::SimulatedMission const& p_mission,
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
