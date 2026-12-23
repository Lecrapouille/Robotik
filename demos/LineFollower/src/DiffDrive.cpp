// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DiffDrive.hpp"

#include "RobotIK/Common/Mobility/WheelLayout.hpp"

#include <cmath>
#include <numbers>

#define WHEEL_TIME_CONSTANT_S 0.05

// -----------------------------------------------------------------------------
robotik::WheelLayout DriveGeometry::layout() const
{
    // Left then right; the axes point to -Y, so @c sign flips both wheels.
    using Wheel = robotik::WheelLayout::Wheel;
    Wheel const wheels[2] = {
        { axle, track / 2.0, sign, 0.0, radius, Wheel::Kind::Fixed },
        { axle, -track / 2.0, sign, 0.0, radius, Wheel::Kind::Fixed }
    };
    return robotik::require(robotik::WheelLayout::create(wheels));
}

// -----------------------------------------------------------------------------
void DriveGeometry::twist(robotik::AngularVelocity p_left,
                          robotik::AngularVelocity p_right,
                          robotik::LinearVelocity& p_speed,
                          robotik::AngularVelocity& p_yaw_rate) const
{
    robotik::AngularVelocity const speeds[2] = { p_left, p_right };
    robotik::PlanarVelocity const v = layout().toBaseVelocity(speeds);
    p_speed = v.forward;
    p_yaw_rate = v.yaw;
}

// -----------------------------------------------------------------------------
void DriveGeometry::wheels(robotik::LinearVelocity p_speed,
                           robotik::AngularVelocity p_yaw_rate,
                           robotik::AngularVelocity& p_left,
                           robotik::AngularVelocity& p_right) const
{
    robotik::AngularVelocity speeds[2];
    layout().toWheelSpeeds({ p_speed, sideOf(p_yaw_rate), p_yaw_rate }, speeds);
    p_left = speeds[0];
    p_right = speeds[1];
}

// -----------------------------------------------------------------------------
Pose2 DriveGeometry::integrate(Pose2 const& p_pose,
                               robotik::LinearVelocity p_speed,
                               robotik::AngularVelocity p_yaw_rate,
                               robotik::Seconds p_dt) const
{
    robotik::Pose start;
    start.position = { p_pose.x.value(), p_pose.y.value(), 0.0 };
    start.rotation =
        robotik::Quaternion::fromAngleAxis(p_pose.yaw, { 0.0, 0.0, 1.0 });
    robotik::Pose const end = robotik::integrate(
        start, { p_speed, sideOf(p_yaw_rate), p_yaw_rate }, p_dt);
    return { robotik::Length(end.position.x),
             robotik::Length(end.position.y),
             robotik::yaw(end.rotation) };
}

// -----------------------------------------------------------------------------
robotik::LinearVelocity
DriveGeometry::sideOf(robotik::AngularVelocity p_yaw_rate) const
{
    // The axle does not slide sideways: the origin, ahead of the axle by
    // -axle, moves to the side at yaw rate times that distance.
    return robotik::LinearVelocity(-p_yaw_rate.value() * axle.value());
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
void DiffDriveBackend::write(robotik::RobotIo& p_robot,
                             robotik::Seconds p_dt) noexcept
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
