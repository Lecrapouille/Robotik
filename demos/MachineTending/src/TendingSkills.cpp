// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "../../common/ArmMotion.hpp"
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
using demo_motion::minimumJerk;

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
//! Compute the reference orientation once per move to avoid wrist drift.
static robotik::Quaternion homeOrientation(robotik::Robot const& p_robot)
{
    // The six joints of this arm turn.
    robotik::JointSet const& joints = p_robot.getJoints();
    robotik::JointPosture home;
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        home.angles[joints.getName(id)] = robotik::Radians(joints.getHome(id));
    }
    return p_robot.requireFramePose(p_robot.getTool(), home).rotation;
}

// -----------------------------------------------------------------------------
//! Track the target in the base frame with the cup facing down.
static bool servo(robotik::Robot& p_robot,
                  robotik::Vector3 const& p_position,
                  robotik::Quaternion const& p_down)
{
    // Only the base angle changes the direction of the vertical cup.
    double const turn = std::atan2(p_position.y, p_position.x) -
                        p_robot.getJoints().getHome(0);
    auto const yaw = robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                                  robotik::Radians(0.0),
                                                  robotik::Radians(turn));
    return demo_motion::servo(p_robot, { p_position, yaw * p_down });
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
        m_down = homeOrientation(robot);
        m_from = robot.requireFramePose(robot.getTool()).position;
        m_to = robotik::toBase(p_context,
                               { station->position.x, station->position.y, HOVER_Z });
        m_started = true;
    }
    m_elapsed += p_dt;
    double const s = m_elapsed.value() / m_duration.value();
    (void)servo(robot, around(m_from, m_to, minimumJerk(s)), m_down);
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
CarrySkill::CarrySkill(robotik::VacuumGripper* p_cup,
                       std::string p_from,
                       std::string p_to,
                       std::vector<std::string> p_parts,
                       robotik::Seconds p_duration)
    : m_cup(p_cup),
      m_from(std::move(p_from)),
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
//! Locate the part and its destination in the same snapshot.
Status CarrySkill::beginTransfer(robotik::RobotContext& p_context)
{
    robotik::Robot& robot = p_context.robot;
    robotik::WorldObject const* from = p_context.beliefs.find(m_from);
    robotik::WorldObject const* to = p_context.beliefs.find(m_to);
    if (from == nullptr || to == nullptr)
    {
        return fail("unknown_object",
                    (from == nullptr ? m_from : m_to) + " is not in the beliefs");
    }
    m_down = homeOrientation(robot);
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
    return Status::SUCCESS;
}

// -----------------------------------------------------------------------------
//! Keep suction changes synchronous with the five trajectory segments.
robotik::Vector3 CarrySkill::targetAt(double p_s)
{
    auto const hover = [](robotik::Vector3 p_point)
    {
        p_point.z = HOVER_Z;
        return p_point;
    };
    robotik::Vector3 target;
    if (p_s < TAKEN)
    {
        // Down to the part, the suction on: it holds as soon as the cup
        // touches the part.
        m_cup->setSuction(!m_part.empty());
        target = around(m_start, m_take, minimumJerk(p_s / TAKEN));
    }
    else if (p_s < LIFTED)
    {
        target = line(m_take, hover(m_take), minimumJerk((p_s - TAKEN) / (LIFTED - TAKEN)));
    }
    else if (p_s < ACROSS)
    {
        target = around(hover(m_take), hover(m_put),
                        minimumJerk((p_s - LIFTED) / (ACROSS - LIFTED)));
    }
    else if (p_s < PUT)
    {
        target = line(hover(m_put), m_put, minimumJerk((p_s - ACROSS) / (PUT - ACROSS)));
    }
    else
    {
        // The part is in place: the suction off, the cup goes up.
        m_cup->setSuction(false);
        target = line(m_put, hover(m_put), minimumJerk((p_s - PUT) / (1.0 - PUT)));
    }
    return target;
}

// -----------------------------------------------------------------------------
Status CarrySkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    if (m_cup == nullptr)
    {
        return fail("no_gripper", "no vacuum cup on the arm");
    }
    // Freeze both endpoints before the part starts moving.
    if (!m_started && beginTransfer(p_context) != Status::SUCCESS)
    {
        return Status::FAILURE;
    }
    m_elapsed += p_dt;
    double const s = m_elapsed.value() / m_duration.value();
    auto const target = targetAt(s);

    // Label only a part that actually attached to the cup.
    if (m_cup->isHolding() && !m_part.empty())
    {
        m_cup->setLabel(m_part);
    }
    (void)servo(p_context.robot, target, m_down);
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
