// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TendingSkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>

namespace tending
{

using robotik::Status;

//! Height of the cup above the floor when it moves between the stations
//! (world frame, m): above the walls of the machines.
static constexpr double HOVER_Z = 0.22;
//! The cup stops this far above the top of a part: the suction holds
//! within 2 cm (VACUUM_CONTACT_DISTANCE), and the arm goes a little lower
//! than its target while it slows down (m).
static constexpr double PRESS = -0.005;
//! Height of the bottom of a part above the floor of a station when the
//! cup lets it go (m).
static constexpr double DROP = 0.005;

//! Parts of a carry, as fractions of its duration: down to the part, up,
//! across, down, (release), up.
static constexpr double TAKEN = 0.22;
static constexpr double LIFTED = 0.32;
static constexpr double ACROSS = 0.66;
static constexpr double PUT = 0.92;

// -----------------------------------------------------------------------------
//! Smooth move from 0 to 1: no speed at both ends (minimum jerk).
static double smooth(double p_s)
{
    double const s = std::clamp(p_s, 0.0, 1.0);
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

// -----------------------------------------------------------------------------
//! Point between @p p_a and @p p_b at @p p_s (0 to 1), turning around the
//! base of the arm: the angle and the distance to the base change
//! together, so that the cup goes round the arm and not through it.
static robotik::Vector3 around(robotik::Vector3 const& p_a,
                               robotik::Vector3 const& p_b,
                               double p_s)
{
    double const a0 = std::atan2(p_a.y, p_a.x);
    double a1 = std::atan2(p_b.y, p_b.x);
    a1 = a0 + std::remainder(a1 - a0, 2.0 * M_PI);
    double const r0 = std::hypot(p_a.x, p_a.y);
    double const r1 = std::hypot(p_b.x, p_b.y);
    double const a = a0 + (a1 - a0) * p_s;
    double const r = r0 + (r1 - r0) * p_s;
    return { r * std::cos(a), r * std::sin(a), p_a.z + (p_b.z - p_a.z) * p_s };
}

// -----------------------------------------------------------------------------
//! Straight line from @p p_a to @p p_b at @p p_s (0 to 1).
static robotik::Vector3 line(robotik::Vector3 const& p_a,
                             robotik::Vector3 const& p_b,
                             double p_s)
{
    return p_a + p_s * (p_b - p_a);
}

// -----------------------------------------------------------------------------
//! How the cup points above @p p_point (base frame): down, as at the home
//! of the arm, turned with the base toward the point. Taken from the home
//! and not from the measured cup, so that small errors do not add up from
//! one move to the next and the wrist does not wind.
static robotik::Quaternion facing(robotik::Robot const& p_robot,
                                  robotik::Vector3 const& p_point)
{
    // The six joints of this arm turn.
    robotik::JointSet const& joints = p_robot.getJoints();
    robotik::JointPosture home;
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        home.angles[joints.getName(id)] = robotik::Radians(joints.getHome(id));
    }
    robotik::Quaternion const down =
        p_robot.requireFramePose(p_robot.getTool(), home).rotation;
    double const turn = std::atan2(p_point.y, p_point.x) - joints.getHome(0);
    return robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                        robotik::Radians(0.0),
                                        robotik::Radians(turn)) *
           down;
}

// -----------------------------------------------------------------------------
//! Puts the cup at @p p_position (base frame), pointing down: one inverse
//! kinematics from the measured joints, then each joint driven
//! to its solution. False when there is no solution.
static bool servo(robotik::RobotContext& p_context, robotik::Vector3 const& p_position)
{
    robotik::Robot& robot = p_context.robot;
    auto const solution = robot.inverseKinematics(
        robot.getTool(), { p_position, facing(robot, p_position) });
    if (!solution)
    {
        return false;
    }
    robotik::JointSet& joints = robot.getJoints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        joints.moveTo(id, (*solution)[id]);
    }
    return true;
}

// -----------------------------------------------------------------------------
//! The vacuum cup of the arm.
static robotik::VacuumGripper* cupOf(robotik::RobotContext& p_context)
{
    return p_context.robot.getActuators().findFirst<robotik::VacuumGripper>();
}

// -----------------------------------------------------------------------------
//! True when @p p_point is over the footprint of @p p_station.
static bool over(robotik::WorldObject const& p_station, robotik::Vector3 const& p_point)
{
    return std::abs(p_point.x - p_station.position.x) <= 0.5 * p_station.size.x &&
           std::abs(p_point.y - p_station.position.y) <= 0.5 * p_station.size.y;
}

// -----------------------------------------------------------------------------
//! Where the cup lets a part go in @p p_station (world frame): its middle,
//! the part just above the floor of the station.
static robotik::Vector3 putIn(robotik::WorldObject const& p_station, double p_part_height)
{
    double const floor = p_station.position.z - 0.5 * p_station.size.z;
    return { p_station.position.x,
             p_station.position.y,
             floor + 0.005 + DROP + p_part_height };
}

// ----------------------------------------------------------------------------
GotoSkill::GotoSkill(std::string p_station, robotik::Seconds p_duration)
    : m_station(std::move(p_station)), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
void GotoSkill::reset()
{
    m_started = false;
    m_elapsed = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
Status GotoSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    if (!m_started)
    {
        robotik::WorldObject const* station = p_context.beliefs.find(m_station);
        if (station == nullptr)
        {
            return fail("unknown_object", m_station + " is not in the beliefs");
        }
        m_from = robot.requireFramePose(robot.getTool()).position;
        m_to = robotik::toBase(p_context,
                               { station->position.x, station->position.y, HOVER_Z });
        m_started = true;
    }
    m_elapsed += p_dt;
    double const s = m_elapsed.value() / m_duration.value();
    (void)servo(p_context, around(m_from, m_to, smooth(s)));
    // Finished when the time is over: the cell is measured on the length
    // of the run, not on how fast the motors follow.
    return s >= 1.0 - 1e-9 ? Status::SUCCESS : Status::RUNNING;
}

// -----------------------------------------------------------------------------
void GotoSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// ----------------------------------------------------------------------------
CarrySkill::CarrySkill(std::string p_from,
                       std::string p_to,
                       std::vector<std::string> p_parts,
                       robotik::Seconds p_duration)
    : m_from(std::move(p_from)),
      m_to(std::move(p_to)),
      m_parts(std::move(p_parts)),
      m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
void CarrySkill::reset()
{
    m_started = false;
    m_elapsed = robotik::Seconds{};
    m_part.clear();
}

// -----------------------------------------------------------------------------
Status CarrySkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    robotik::VacuumGripper* cup = cupOf(p_context);
    if (cup == nullptr)
    {
        return fail("no_gripper", "no vacuum cup on the arm");
    }
    if (!m_started)
    {
        robotik::WorldObject const* from = p_context.beliefs.find(m_from);
        robotik::WorldObject const* to = p_context.beliefs.find(m_to);
        if (from == nullptr || to == nullptr)
        {
            return fail("unknown_object",
                        (from == nullptr ? m_from : m_to) + " is not in the beliefs");
        }
        m_start = robot.requireFramePose(robot.getTool()).position;
        // The first part that lies in the station; none: the same moves,
        // empty, down to the floor of the station.
        double height = 0.04;
        robotik::Vector3 take{ from->position.x,
                               from->position.y,
                               from->position.z + 0.5 * from->size.z };
        m_part.clear();
        for (std::string const& id : m_parts)
        {
            robotik::WorldObject const* part = p_context.beliefs.find(id);
            if (part != nullptr && over(*from, part->position) &&
                part->position.z < from->position.z + 0.5 * from->size.z + 0.01)
            {
                m_part = id;
                height = part->size.z;
                take = { part->position.x,
                         part->position.y,
                         part->position.z + 0.5 * part->size.z - PRESS };
                break;
            }
        }
        m_take = robotik::toBase(p_context, take);
        m_put = robotik::toBase(p_context, putIn(*to, height));
        m_started = true;
    }
    m_elapsed += p_dt;
    double const s = m_elapsed.value() / m_duration.value();
    auto const hover = [](robotik::Vector3 p_point)
    {
        p_point.z = HOVER_Z;
        return p_point;
    };
    robotik::Vector3 target;
    if (s < TAKEN)
    {
        // Down to the part, the suction on: it holds as soon as the cup
        // touches the part.
        cup->setSuction(!m_part.empty());
        target = around(m_start, m_take, smooth(s / TAKEN));
    }
    else if (s < LIFTED)
    {
        target = line(m_take, hover(m_take), smooth((s - TAKEN) / (LIFTED - TAKEN)));
    }
    else if (s < ACROSS)
    {
        target = around(hover(m_take), hover(m_put),
                        smooth((s - LIFTED) / (ACROSS - LIFTED)));
    }
    else if (s < PUT)
    {
        target = line(hover(m_put), m_put, smooth((s - ACROSS) / (PUT - ACROSS)));
    }
    else
    {
        // The part is in place: the suction off, the cup goes up.
        cup->setSuction(false);
        target = line(m_put, hover(m_put), smooth((s - PUT) / (1.0 - PUT)));
    }
    if (cup->isHolding() && !m_part.empty())
    {
        cup->setLabel(m_part);
    }
    (void)servo(p_context, target);
    return s >= 1.0 - 1e-9 ? Status::SUCCESS : Status::RUNNING;
}

// -----------------------------------------------------------------------------
void CarrySkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// ----------------------------------------------------------------------------
MachineSkill::MachineSkill(Machine& p_machine, robotik::Seconds p_duration)
    : m_machine(p_machine), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
void MachineSkill::reset()
{
    m_elapsed = robotik::Seconds{};
    m_machine.working = false;
}

// -----------------------------------------------------------------------------
Status MachineSkill::tick(robotik::CellContext&, robotik::Seconds p_dt)
{
    m_machine.working = true;
    m_elapsed += p_dt;
    if (m_elapsed.value() >= m_duration.value() - 1e-9)
    {
        m_machine.working = false;
        return Status::SUCCESS;
    }
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void MachineSkill::cancel(robotik::CellContext&)
{
    m_machine.working = false;
}

} // namespace tending
