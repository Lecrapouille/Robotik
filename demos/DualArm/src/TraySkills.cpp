// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TraySkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"

#include <algorithm>
#include <cmath>

namespace dual_arm
{

using robotik::Status;

//! Tool close enough to the end of a straight move (m).
static constexpr double PATH_TOLERANCE = 0.015;
//! The tool first comes this high above the start of the path (m): clear
//! of the glasses.
static constexpr double APPROACH_HEIGHT = 0.12;
//! Close enough to the approach point to go down (m).
static constexpr double APPROACH_TOLERANCE = 0.02;
//! On its way to the tray, the tool chases a point at most this far ahead
//! of it: small steps for the inverse kinematics (m).
static constexpr double APPROACH_STEP = 0.05;
//! Vertical speed of the tool on its way down to the tray and back up (m/s).
static constexpr double DESCENT_SPEED = 0.06;
//! Slower when it looks for the contact, the last centimetres (m/s).
static constexpr double SEARCH_SPEED = 0.01;
//! Height above the believed top where the search starts (m).
static constexpr double SEARCH_HEIGHT = 0.01;
//! The tool touches when it feels this force (N).
static constexpr double TOUCH_FORCE = 1.0;
//! Speed of the tool per newton of force error, keeping the force (m/s/N).
static constexpr double ADMITTANCE = 0.002;
//! The tool does not go deeper than this under the believed top: no tray
//! there (m).
static constexpr double DEEPEST = 0.02;

// -----------------------------------------------------------------------------
//! Puts the tool of the robot of @p_context at @p_target (base
//! frame): one inverse kinematics from the current joints, then each joint
//! of the arm servoed to its solution. A tool joint (the spindle of a
//! drill) is left to its own motor. False when there is no solution.
static bool servo(robotik::RobotContext& p_context,
                  robotik::Pose const& p_target)
{
    robotik::Robot& robot = p_context.robot;
    auto const solution = robot.inverseKinematics(robot.getTool(), p_target);
    if (!solution)
    {
        return false;
    }
    robotik::JointGroup const* arm =
        robot.getActuators().findFirst<robotik::JointGroup>();
    robotik::JointSet& joints = robot.getJoints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        if (arm == nullptr || arm->hasJoint(id))
        {
            joints.moveTo(id, (*solution)[id]);
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Minimum-jerk profile: 0 at 0, 1 at 1, no speed nor acceleration
//! at both ends.
static double minimumJerk(double p_s)
{
    double const s = std::clamp(p_s, 0.0, 1.0);
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

// ----------------------------------------------------------------------------
PathSkill::PathSkill(robotik::Vector3 const& p_offset,
                     robotik::Seconds p_duration)
    : m_offset(p_offset), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
PathSkill::PathSkill(std::string p_object, robotik::Seconds p_duration)
    : m_object(std::move(p_object)), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
PathSkill::PathSkill(std::string p_object,
                     robotik::Length p_below,
                     robotik::Seconds p_duration)
    : m_object(std::move(p_object)),
      m_below(p_below.value()),
      m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
Status PathSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    if (!m_started)
    {
        m_from = robot.requireFramePose(robot.getTool());
        m_to = m_from.position + m_offset;
        if (!m_object.empty())
        {
            robotik::WorldObject const* object =
                p_context.beliefs.find(m_object);
            if (object == nullptr)
            {
                return fail("unknown_object",
                            m_object + " is not in the beliefs");
            }
            robotik::Vector3 const above = robotik::toBase(p_context, object->position);
            m_to = robotik::Vector3(above.x, above.y, m_from.position.z);
            if (m_below)
            {
                double const bottom = object->position.z - 0.5 * object->size.z;
                m_to.z = robotik::toBase(p_context,
                                robotik::Vector3(0.0, 0.0, bottom - *m_below))
                             .z;
            }
        }
        m_elapsed = robotik::Seconds{};
        m_started = true;
    }
    m_elapsed += p_dt;
    double const s = m_elapsed.value() / std::max(1e-3, m_duration.value());
    double const k = minimumJerk(s);
    robotik::Pose const target{ m_from.position + k * (m_to - m_from.position),
                                m_from.rotation };
    if (!servo(p_context, target))
    {
        return fail("no_ik_solution", "no joint solution on the way");
    }
    double const left =
        robotik::distance(robot.requireFramePose(robot.getTool()).position, m_to)
            .value();
    return s >= 1.0 && left < PATH_TOLERANCE ? Status::SUCCESS
                                             : Status::RUNNING;
}

// -----------------------------------------------------------------------------
void PathSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// ----------------------------------------------------------------------------
TraceSkill::TraceSkill(std::string p_tray,
                       std::vector<robotik::Vector3> p_path,
                       robotik::LinearVelocity p_speed,
                       robotik::Force p_force,
                       robotik::Seconds p_timeout)
    : m_tray(std::move(p_tray)),
      m_path(std::move(p_path)),
      m_speed(p_speed),
      m_force(p_force),
      m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
robotik::Vector3 TraceSkill::along(double p_travel) const
{
    double left = p_travel;
    for (std::size_t i = 1; i < m_offsets.size(); ++i)
    {
        robotik::Vector3 const step = m_offsets[i] - m_offsets[i - 1];
        double const length = step.norm();
        if (left <= length && length > 0.0)
        {
            return m_offsets[i - 1] + (left / length) * step;
        }
        left -= length;
    }
    return m_offsets.back();
}

// -----------------------------------------------------------------------------
Status TraceSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    // The arm that carries the tray, found by what its cup holds.
    robotik::Robot const* holder = nullptr;
    for (robotik::Robot const* robot : p_context.team)
    {
        holder = holder == nullptr && robotik::heldObject(*robot) == m_tray
                     ? robot
                     : holder;
    }
    if (holder == nullptr)
    {
        return fail("not_held", "no arm holds " + m_tray);
    }
    robotik::Pose const carrier = holder->requireWorldPose(holder->getTool());
    auto const* sensor =
        p_context.robot.getSensors().findFirst<robotik::ForceTorqueSensor>();
    if (sensor == nullptr || !sensor->getReading().valid)
    {
        return sensor == nullptr
                   ? fail("no_force_sensor", "no force sensor on the robot")
                   : fail("no_force_reading", "the force sensor gives nothing");
    }
    if (m_offsets.empty())
    {
        robotik::WorldObject const* tray = p_context.beliefs.find(m_tray);
        if (tray == nullptr || m_path.empty())
        {
            return tray == nullptr ? fail("unknown_object",
                                          m_tray + " is not in the beliefs")
                                   : fail("empty_path", "the path is empty");
        }
        // Shared beliefs: the world frame, as the pose of the carrier.
        for (robotik::Vector3 const& point : m_path)
        {
            m_offsets.push_back(carrier.inverse() * (tray->position + point));
        }
        m_height = APPROACH_HEIGHT;
    }

    // Force of the contact along the tool, pushing it back (N): the tool
    // points down, the tray pushes it up.
    double const felt =
        (sensor->getReading().wrench.force - m_tare).z.value();

    // Where the tool goes now: over the path, or on it and pressing.
    double const dt = p_dt.value();
    robotik::Robot const& self = p_context.robot;
    robotik::Vector3 const tool =
        self.requireWorldPose(self.getTool()).position;
    switch (m_phase)
    {
        case Phase::Approach:
        {
            robotik::Vector3 const above = carrier * m_offsets.front() +
                                           robotik::Vector3(0.0, 0.0, m_height);
            if (robotik::distance(tool, above).value() < APPROACH_TOLERANCE)
            {
                // Nothing touches yet: what the sensor reads is the tool.
                m_tare = sensor->getReading().wrench.force;
                m_phase = Phase::Descend;
            }
            break;
        }
        case Phase::Descend:
            m_height -=
                (m_height > SEARCH_HEIGHT ? DESCENT_SPEED : SEARCH_SPEED) * dt;
            if (felt > TOUCH_FORCE)
            {
                m_phase = Phase::Follow;
            }
            else if (m_height < -DEEPEST)
            {
                return fail("no_contact",
                            "the tool felt no " + m_tray + " under it");
            }
            break;
        case Phase::Follow:
        {
            double const length = [this]
            {
                double total = 0.0;
                for (std::size_t i = 1; i < m_offsets.size(); ++i)
                {
                    total += (m_offsets[i] - m_offsets[i - 1]).norm();
                }
                return total;
            }();
            // Too much force: up; too little: down.
            m_height += std::clamp(ADMITTANCE * (felt - m_force.value()),
                                   -SEARCH_SPEED,
                                   SEARCH_SPEED) *
                        dt;
            m_height = std::max(m_height, -DEEPEST);
            m_travel = std::min(length, m_travel + m_speed.value() * dt);
            m_phase = m_travel >= length ? Phase::Lift : m_phase;
            break;
        }
        case Phase::Lift:
            m_height = std::min(APPROACH_HEIGHT, m_height + DESCENT_SPEED * dt);
            break;
    }
    robotik::Vector3 goal =
        carrier * along(m_travel) + robotik::Vector3(0.0, 0.0, m_height);
    if (m_phase == Phase::Approach &&
        robotik::distance(goal, tool).value() > APPROACH_STEP)
    {
        goal = tool + (APPROACH_STEP / (goal - tool).norm()) * (goal - tool);
    }
    robotik::Vector3 const at = robotik::toBase(p_context, goal);
    if (!servo(p_context, { at, robotik::pointingDown(at) }))
    {
        return fail("no_ik_solution", "no joint solution on the path");
    }

    if (m_phase == Phase::Lift && m_height >= APPROACH_HEIGHT)
    {
        return Status::SUCCESS;
    }
    m_elapsed += p_dt;
    if (m_elapsed > m_timeout)
    {
        return fail("timeout",
                    "the path on " + m_tray + " is not done after " +
                        std::to_string(static_cast<int>(m_timeout.value())) +
                        " s");
    }
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void TraceSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

} // namespace dual_arm
