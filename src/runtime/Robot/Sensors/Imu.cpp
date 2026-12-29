// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Sensors/Imu.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"

#include <algorithm>
#include <cmath>

static constexpr double STANDARD_GRAVITY = 9.80665;

namespace robotik
{

// -----------------------------------------------------------------------------
//! Rotation vector (axis * angle) of a unit quaternion.
static Vector3 rotationVector(Quaternion p_q)
{
    if (p_q.w < 0.0)
    {
        p_q = Quaternion(-p_q.w, -p_q.x, -p_q.y, -p_q.z);
    }
    Vector3 const axis(p_q.x, p_q.y, p_q.z);
    double const sine = compages::vector::norm(axis);
    if (sine < 1e-12)
    {
        return axis * 2.0;
    }
    double const angle = 2.0 * std::atan2(sine, std::clamp(p_q.w, -1.0, 1.0));
    return axis * (angle / sine);
}

// -----------------------------------------------------------------------------
Imu::Imu(std::string p_name, ImuDesc p_config)
    : TypedSensor(std::move(p_name), p_config.frequency, p_config.latency),
      m_config(std::move(p_config))
{
}

// -----------------------------------------------------------------------------
void Imu::restart()
{
    TypedSensor::restart();
    m_history = 0;
    m_previous_velocity = Vector3::ZERO;
}

// -----------------------------------------------------------------------------
Result<void> Imu::prepare(RobotRuntime const& p_robot)
{
    std::optional<LinkRef> const link =
        p_robot.robot().findLink(m_config.parent);
    if (!link)
    {
        return failure("IMU '" + getName() + "': unknown link '" +
                       m_config.parent + "'");
    }
    m_link = *link;
    return TypedSensor::prepare(p_robot);
}

// -----------------------------------------------------------------------------
bool Imu::simulate(RobotRuntime const& p_robot, ImuReading& p_reading) noexcept
{
    Seconds const now = p_reading.stamp;
    Pose const pose = p_robot.getTrueWorldPose(m_link) * m_config.mount;
    Vector3 velocity = Vector3::ZERO;
    Vector3 acceleration = Vector3::ZERO;
    Vector3 angular_velocity = Vector3::ZERO;

    double const dt = (now - m_previous_stamp).value();
    if (m_history > 0 && dt > 0.0)
    {
        velocity = (pose.position - m_previous_pose.position) * (1.0 / dt);
        if (m_history > 1)
        {
            acceleration = (velocity - m_previous_velocity) * (1.0 / dt);
        }
        angular_velocity = rotationVector(m_previous_pose.rotation.conjugate() *
                                          pose.rotation) *
                           (1.0 / dt);
    }

    Quaternion const to_sensor = pose.rotation.conjugate();
    Vector3 const specific_force =
        to_sensor * (acceleration + Vector3(0.0, 0.0, STANDARD_GRAVITY));

    p_reading.acceleration = withUnit<LinearAcceleration>(
        applyNoise(m_config.accelerometer, specific_force, m_random));
    p_reading.angular_velocity = withUnit<AngularVelocity>(
        applyNoise(m_config.gyroscope, angular_velocity, m_random));
    p_reading.orientation = pose.rotation;

    m_previous_pose = pose;
    m_previous_velocity = velocity;
    m_previous_stamp = now;
    m_history = std::min(m_history + 1, 2);
    return true;
}

} // namespace robotik
