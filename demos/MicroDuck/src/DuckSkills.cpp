// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DuckSkills.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"

#include <algorithm>

// -----------------------------------------------------------------------------
/// Viscous brake after a lost IMU (JointGains::velocity_kp).
static void damp(robotik::JointSet& p_joints,
                 std::vector<robotik::JointId> const& p_ids)
{
    for (robotik::JointId const id : p_ids)
    {
        p_joints.spin(id, 0.0);
    }
}

// -----------------------------------------------------------------------------
// ****************************************************************************
StandSkill::StandSkill(DuckBody p_body,
                       std::vector<double> p_posture,
                       robotik::Seconds p_duration)
    : m_body(std::move(p_body)),
      m_posture(std::move(p_posture)),
      m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
void StandSkill::reset()
{
    m_elapsed = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
robotik::Status StandSkill::tick(robotik::RobotContext& p_context,
                                 robotik::Seconds p_dt)
{
    robotik::JointSet& joints = p_context.robot.getJoints();
    for (std::size_t i = 0; i < m_body.joints.size(); ++i)
    {
        joints.moveTo(m_body.joints[i], m_posture[i]);
    }
    m_elapsed = m_elapsed + p_dt;
    return m_elapsed >= m_duration ? robotik::Status::SUCCESS
                                   : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void StandSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// -----------------------------------------------------------------------------
// ****************************************************************************
WalkSkill::WalkSkill(DuckBody p_body,
                     DuckPolicy& p_policy,
                     robotik::PlanarVelocity const& p_command,
                     DuckHead const& p_head,
                     robotik::Seconds p_duration,
                     robotik::Seconds p_period)
    : m_body(std::move(p_body)),
      m_policy(p_policy),
      m_command(p_command),
      m_head(p_head),
      m_duration(p_duration),
      m_period(p_period),
      m_positions(m_body.joints.size()),
      m_velocities(m_body.joints.size())
{
}

// -----------------------------------------------------------------------------
void WalkSkill::reset()
{
    // The policy keeps its last action from one walk to the next (Forward
    // then TurnLeft): the scenario logic resets it with the episode.
    m_elapsed = robotik::Seconds{};
    m_wait = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
robotik::Status WalkSkill::tick(robotik::RobotContext& p_context,
                                robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    auto const* imu = robot.findSensor<robotik::Imu>(m_body.imu);
    if (imu == nullptr || !imu->getReading().valid)
    {
        damp(robot.getJoints(), m_body.joints);
        return fail("no_imu_reading", "the IMU gives no valid reading");
    }

    m_wait = m_wait - p_dt;
    if (m_wait.value() <= 1e-9)
    {
        m_wait = m_wait + m_period;
        robotik::JointSet& joints = robot.getJoints();
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            m_positions[i] = joints.getPosition(m_body.joints[i]);
            m_velocities[i] = joints.getVelocity(m_body.joints[i]);
        }
        robotik::PlanarVelocity command{};
        robotik::PlanarVelocity const& limit = m_policy.contract().max_command;
        command.forward =
            std::clamp(m_command.forward, -limit.forward, limit.forward);
        command.lateral =
            std::clamp(m_command.lateral, -limit.lateral, limit.lateral);
        command.yaw = std::clamp(m_command.yaw, -limit.yaw, limit.yaw);
        DuckInput const input{ imu->getReading().orientation,
                               robotik::plain(
                                   imu->getReading().angular_velocity),
                               command,
                               m_head,
                               m_positions,
                               m_velocities };
        std::span<double const> const targets = m_policy.act(input);
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            joints.moveTo(m_body.joints[i], targets[i]);
        }
    }

    m_elapsed = m_elapsed + p_dt;
    bool const done = m_duration.value() > 0.0 && m_elapsed >= m_duration;
    return done ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void WalkSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}
