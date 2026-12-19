// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DiffDrive.hpp"

#include <cmath>
#include <numbers>

#define WHEEL_TIME_CONSTANT_S 0.05

// -----------------------------------------------------------------------------
void DriveGeometry::twist(robotik::AngularVelocity p_left,
                          robotik::AngularVelocity p_right,
                          robotik::LinearVelocity& p_speed,
                          robotik::AngularVelocity& p_yaw_rate) const
{
    double const left = sign * radius.value() * p_left.value();
    double const right = sign * radius.value() * p_right.value();
    p_speed = robotik::LinearVelocity(0.5 * (left + right));
    p_yaw_rate = robotik::AngularVelocity((right - left) / track.value());
}

// -----------------------------------------------------------------------------
void DriveGeometry::wheels(robotik::LinearVelocity p_speed,
                           robotik::AngularVelocity p_yaw_rate,
                           robotik::AngularVelocity& p_left,
                           robotik::AngularVelocity& p_right) const
{
    p_left = robotik::AngularVelocity(
        (p_speed.value() - 0.5 * track.value() * p_yaw_rate.value()) /
        (sign * radius.value()));
    p_right = robotik::AngularVelocity(
        (p_speed.value() + 0.5 * track.value() * p_yaw_rate.value()) /
        (sign * radius.value()));
}

// -----------------------------------------------------------------------------
Pose2 DriveGeometry::integrate(Pose2 const& p_pose,
                               robotik::LinearVelocity p_speed,
                               robotik::AngularVelocity p_yaw_rate,
                               robotik::Seconds p_dt) const
{
    double x = p_pose.x.value() + axle.value() * std::cos(p_pose.yaw.value());
    double y = p_pose.y.value() + axle.value() * std::sin(p_pose.yaw.value());
    double const yaw = p_pose.yaw.value() + (p_yaw_rate * p_dt).value();
    if (std::abs(p_yaw_rate.value()) > 1e-9)
    {
        double const r = p_speed.value() / p_yaw_rate.value();
        x += r * (std::sin(yaw) - std::sin(p_pose.yaw.value()));
        y -= r * (std::cos(yaw) - std::cos(p_pose.yaw.value()));
    }
    else
    {
        x += (p_speed * p_dt).value() * std::cos(p_pose.yaw.value());
        y += (p_speed * p_dt).value() * std::sin(p_pose.yaw.value());
    }
    return { robotik::Length(x - axle.value() * std::cos(yaw)),
             robotik::Length(y - axle.value() * std::sin(yaw)),
             robotik::Radians(std::remainder(yaw, 2.0 * std::numbers::pi)) };
}

// -----------------------------------------------------------------------------
DiffDriveBackend::DiffDriveBackend(std::string p_left,
                                   std::string p_right,
                                   DriveGeometry p_geometry)
    : m_left_name(std::move(p_left)),
      m_right_name(std::move(p_right)),
      m_geometry(p_geometry)
{
}

// -----------------------------------------------------------------------------
void DiffDriveBackend::attach(robotik::RobotIo& p_robot)
{
    m_left = p_robot.requireRevolute(m_left_name);
    m_right = p_robot.requireRevolute(m_right_name);
}

// -----------------------------------------------------------------------------
void DiffDriveBackend::reset(robotik::RobotIo& p_robot)
{
    m_truth = m_start;
    m_speeds[0] = 0.0;
    m_speeds[1] = 0.0;
    p_robot.measureJoint(m_left,
                         robotik::Radians(p_robot.getPosition(m_left.id)),
                         robotik::AngularVelocity(0.0));
    p_robot.measureJoint(m_right,
                         robotik::Radians(p_robot.getPosition(m_right.id)),
                         robotik::AngularVelocity(0.0));
    p_robot.measureBase({ pose(), {} });
}

// -----------------------------------------------------------------------------
void DiffDriveBackend::write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept
{
    double const dt = p_dt.value();
    double const blend = 1.0 - std::exp(-dt / WHEEL_TIME_CONSTANT_S);
    robotik::Revolute const wheels[2] = { m_left, m_right };
    for (int i = 0; i < 2; ++i)
    {
        // A disabled or position controlled wheel brakes.
        robotik::Revolute const wheel = wheels[i];
        double const target =
            p_robot.getMode(wheel.id) == robotik::JointMode::Velocity
                ? p_robot.getTarget(wheel.id)
                : 0.0;
        m_speeds[i] += (target - m_speeds[i]) * blend;
        robotik::AngularVelocity const speed_i(m_speeds[i]);
        p_robot.measureJoint(wheel,
                             robotik::Radians(p_robot.getPosition(wheel.id)) +
                                 speed_i * p_dt,
                             speed_i);
    }
    robotik::LinearVelocity speed{};
    robotik::AngularVelocity yaw_rate{};
    m_geometry.twist(robotik::AngularVelocity(m_speeds[0]),
                     robotik::AngularVelocity(m_speeds[1]),
                     speed,
                     yaw_rate);
    m_truth = m_geometry.integrate(m_truth, speed, yaw_rate, p_dt);
    p_robot.measureBase({ pose(), {} });
}

// -----------------------------------------------------------------------------
robotik::Pose DiffDriveBackend::pose() const
{
    return {
        { m_truth.x.value(), m_truth.y.value(), m_geometry.height.value() },
        robotik::Quaternion::fromAngleAxis(
            robotik::Radians(m_truth.yaw.value()), { 0.0, 0.0, 1.0 })
    };
}
