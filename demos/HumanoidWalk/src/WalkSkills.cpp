// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "WalkSkills.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"

#include <algorithm>

//! Gravity along the IMU z axis above which the robot lies down (upright: -1).
#define FALLEN_GRAVITY_Z -0.5

// -----------------------------------------------------------------------------
//! Apply a brake that increases with speed, without pulling the joints towards
//! a fixed position. JointGains::velocity_kp uses kd. If the balance sensor is
//! lost, the robot settles towards the ground instead of holding a stiff
//! posture.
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
StandSkill::StandSkill(WalkBody p_body,
                       std::vector<double> p_posture,
                       robotik::Seconds p_duration,
                       bool& p_ready)
    : m_ready(p_ready),
      m_body(std::move(p_body)),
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
    m_ready = m_elapsed >= m_duration;
    return m_ready ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void StandSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// -----------------------------------------------------------------------------
// ****************************************************************************
WalkDrive::WalkDrive(WalkBody p_body,
                     WalkPolicy& p_policy,
                     robotik::Seconds p_period)
    : m_body(std::move(p_body)),
      m_policy(p_policy),
      m_period(p_period),
      m_positions(m_body.joints.size()),
      m_velocities(m_body.joints.size())
{
}

// -----------------------------------------------------------------------------
void WalkDrive::reset()
{
    m_policy.reset();
    m_wait = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
WalkDrive::State WalkDrive::update(robotik::RobotContext& p_context,
                                   robotik::Seconds p_dt,
                                   robotik::PlanarVelocity const& p_command)
{
    robotik::Robot& robot = p_context.robot;
    auto const* imu = m_body.imu;
    if (imu == nullptr || !imu->getReading().valid)
    {
        damp(robot.getJoints(), m_body.joints);
        return State::NoImu;
    }
    robotik::ImuReading const& reading = imu->getReading();
    robotik::Vector3 const gravity =
        reading.orientation.conjugate() * robotik::Vector3(0.0, 0.0, -1.0);
    if (gravity.z > FALLEN_GRAVITY_Z)
    {
        damp(robot.getJoints(), m_body.joints);
        return State::Fallen;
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
            std::clamp(p_command.forward, -limit.forward, limit.forward);
        command.lateral =
            std::clamp(p_command.lateral, -limit.lateral, limit.lateral);
        command.yaw = std::clamp(p_command.yaw, -limit.yaw, limit.yaw);
        WalkInput const input{ reading.orientation,
                               robotik::plain(reading.angular_velocity),
                               command,
                               m_positions,
                               m_velocities };
        std::span<double const> const targets = m_policy.act(input);
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            joints.moveTo(m_body.joints[i], targets[i]);
        }
    }

    return State::Running;
}

// -----------------------------------------------------------------------------
WalkSkill::WalkSkill(WalkDrive& p_drive,
                     robotik::PlanarVelocity const& p_command,
                     robotik::Seconds p_duration)
    : m_drive(p_drive), m_command(p_command), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
void WalkSkill::reset()
{
    m_drive.reset();
    m_elapsed = {};
}

// -----------------------------------------------------------------------------
robotik::Status WalkSkill::tick(robotik::RobotContext& p_context,
                                robotik::Seconds p_dt)
{
    auto const state = m_drive.update(p_context, p_dt, m_command);
    if (state == WalkDrive::State::NoImu)
    {
        return fail("no_imu_reading", "the IMU gives no valid reading");
    }
    if (state == WalkDrive::State::Fallen)
    {
        return fail("fallen", "the body is tilted too much: the robot fell");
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
