// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "../../common/ArmMotion.hpp"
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
using demo_motion::minimumJerk;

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
        m_arm = robot.getActuators().findFirst<robotik::JointGroup>();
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
    if (!demo_motion::servo(robot, target, m_arm))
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
    m_offsets.reserve(m_path.size());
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
//! Rigid motion preserves arc length. Measure once in the carrier frame.
void TraceSkill::bindPath(robotik::Pose const& p_carrier,
                          robotik::Vector3 const& p_origin)
{
    auto const inverse = p_carrier.inverse();
    m_length = 0.0;
    for (auto const& point : m_path)
    {
        auto const offset = inverse * (p_origin + point);
        if (!m_offsets.empty())
        {
            m_length += (offset - m_offsets.back()).norm();
        }
        m_offsets.push_back(offset);
    }
    m_height = APPROACH_HEIGHT;
}

// -----------------------------------------------------------------------------
//! Stop the descent if the expected surface is missing.
bool TraceSkill::updateContact(robotik::Pose const& p_carrier,
                               robotik::Vector3 const& p_tool,
                               robotik::Vector3N const& p_force,
                               robotik::Seconds p_dt)
{
    // Force of the contact along the tool, pushing it back (N): the tool
    // points down, the tray pushes it up.
    double const felt = (p_force - m_tare).z.value();

    // Where the tool goes now: over the path, or on it and pressing.
    double const dt = p_dt.value();
    switch (m_phase)
    {
        case Phase::Approach:
        {
            robotik::Vector3 const above = p_carrier * m_offsets.front() +
                                           robotik::Vector3(0.0, 0.0, m_height);
            if (robotik::distance(p_tool, above).value() < APPROACH_TOLERANCE)
            {
                // Nothing touches yet: what the sensor reads is the tool.
                m_tare = p_force;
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
                return false;
            }
            break;
        case Phase::Follow:
        {
            // Too much force: up; too little: down.
            m_height += std::clamp(ADMITTANCE * (felt - m_force.value()),
                                   -SEARCH_SPEED,
                                   SEARCH_SPEED) *
                        dt;
            m_height = std::max(m_height, -DEEPEST);
            m_travel = std::min(m_length, m_travel + m_speed.value() * dt);
            m_phase = m_travel >= m_length ? Phase::Lift : m_phase;
            break;
        }
        case Phase::Lift:
            m_height = std::min(APPROACH_HEIGHT, m_height + DESCENT_SPEED * dt);
            break;
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Recheck the grasp on every tick because the carrier can release the tray.
static std::optional<robotik::Pose> carrierPose(robotik::RobotContext& p_context,
                                                std::string const& p_tray)
{
    for (auto const* robot : p_context.team)
    {
        if (robotik::heldObject(*robot) == p_tray)
        {
            return robot->requireWorldPose(robot->getTool());
        }
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
//! Validate feedback and align the path when starting a new run.
Status TraceSkill::prepareTrace(robotik::RobotContext& p_context,
                                robotik::Pose const& p_carrier)
{
    // Resolve devices once per run. An invalid force sample must stop motion
    // even after a successful approach.
    if (m_offsets.empty())
    {
        auto const& robot = p_context.robot;
        m_arm = robot.getActuators().findFirst<robotik::JointGroup>();
        m_sensor = robot.getSensors().findFirst<robotik::ForceTorqueSensor>();
    }
    if (m_sensor == nullptr)
    {
        return fail("no_force_sensor", "no force sensor on the robot");
    }
    if (!m_sensor->getReading().valid)
    {
        return fail("no_force_reading", "the force sensor gives nothing");
    }
    if (!m_offsets.empty())
    {
        return Status::SUCCESS;
    }

    // Only the initial alignment needs a belief about the tray centre.
    auto const* tray = p_context.beliefs.find(m_tray);
    if (tray == nullptr)
    {
        return fail("unknown_object", m_tray + " is not in the beliefs");
    }
    if (m_path.empty())
    {
        return fail("empty_path", "the path is empty");
    }
    bindPath(p_carrier, tray->position);
    return Status::SUCCESS;
}

// -----------------------------------------------------------------------------
//! Transform the moving reference into the drill base before solving IK.
bool TraceSkill::driveTool(robotik::RobotContext& p_context,
                           robotik::Pose const& p_carrier,
                           robotik::Vector3 const& p_tool) const
{
    // Limit the first IK steps while the tool is still far from the tray.
    robotik::Vector3 goal =
        p_carrier * along(m_travel) + robotik::Vector3(0.0, 0.0, m_height);
    if (m_phase == Phase::Approach)
    {
        auto const delta = goal - p_tool;
        double const distance = delta.norm();
        if (distance > APPROACH_STEP)
        {
            goal = p_tool + (APPROACH_STEP / distance) * delta;
        }
    }
    auto const at = robotik::toBase(p_context, goal);
    return demo_motion::servo(p_context.robot,
                              { at, robotik::pointingDown(at) }, m_arm);
}

// -----------------------------------------------------------------------------
Status TraceSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    auto const carrier = carrierPose(p_context, m_tray);
    if (!carrier)
    {
        return fail("not_held", "no arm holds " + m_tray);
    }
    if (prepareTrace(p_context, *carrier) != Status::SUCCESS)
    {
        return Status::FAILURE;
    }

    // Move the reference with the tray before solving IK in the drill base.
    robotik::Robot const& self = p_context.robot;
    robotik::Vector3 const tool =
        self.requireWorldPose(self.getTool()).position;
    if (!updateContact(*carrier, tool, m_sensor->getReading().wrench.force, p_dt))
    {
        return fail("no_contact", "the tool felt no " + m_tray + " under it");
    }

    if (!driveTool(p_context, *carrier, tool))
    {
        return fail("no_ik_solution", "no joint solution on the path");
    }

    // A completed lift wins over a timeout in the same tick.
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
