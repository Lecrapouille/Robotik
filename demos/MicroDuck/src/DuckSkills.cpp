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
    if (imu == nullptr || !imu->reading().valid)
    {
        robotik::onnx::damp(robot.joints(), m_body.joints);
        return fail("no_imu_reading", "the IMU gives no valid reading");
    }

    m_wait = m_wait - p_dt;
    if (m_wait.value() <= 1e-9)
    {
        m_wait = m_wait + m_period;
        robotik::JointSet& joints = robot.joints();
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            m_positions[i] = joints.position(m_body.joints[i]);
            m_velocities[i] = joints.velocity(m_body.joints[i]);
        }
        DuckInput const input{ imu->reading().orientation,
                               robotik::plain(imu->reading().angular_velocity),
                               robotik::onnx::clamped(
                                   m_command, m_policy.contract().max_command),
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
    p_context.robot.joints().hold();
}
