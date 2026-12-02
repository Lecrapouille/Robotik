// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Sensors/Camera.hpp"

#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Hal/Measurements.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
CameraIntrinsics CameraIntrinsics::fromFov(std::uint32_t p_width,
                                           std::uint32_t p_height,
                                           Radians p_fov)
{
    CameraIntrinsics intrinsics;
    intrinsics.width = p_width;
    intrinsics.height = p_height;
    intrinsics.fy = 0.5 * p_height / std::tan(0.5 * p_fov.value());
    intrinsics.fx = intrinsics.fy;
    intrinsics.cx = 0.5 * p_width;
    intrinsics.cy = 0.5 * p_height;
    return intrinsics;
}

// -----------------------------------------------------------------------------
Radians CameraIntrinsics::getFov() const
{
    return Radians(2.0 * std::atan(0.5 * height / fy));
}

// -----------------------------------------------------------------------------
Vector3 CameraIntrinsics::getRay(double p_u, double p_v) const
{
    return compages::vector::normalize(
        Vector3((p_u - cx) / fx, (p_v - cy) / fy, 1.0));
}

// -----------------------------------------------------------------------------
std::optional<std::array<double, 2>>
CameraIntrinsics::project(Vector3 const& p_point) const
{
    if (p_point.z <= 1e-9)
    {
        return std::nullopt;
    }
    return std::array<double, 2>{ cx + fx * p_point.x / p_point.z,
                                  cy + fy * p_point.y / p_point.z };
}

// -----------------------------------------------------------------------------
Camera::Camera(std::string p_name, CameraDesc p_config)
    : Sensor(std::move(p_name), p_config.frequency),
      m_config(std::move(p_config))
{
}

// -----------------------------------------------------------------------------
bool Camera::sample(RobotRuntime const& p_robot, Seconds p_now)
{
    if (m_source == nullptr)
    {
        return false;
    }

    m_frame.intrinsics = m_config.intrinsics;
    m_frame.pose =
        m_config.parent.empty()
            ? m_config.mount
            : p_robot.robot().requireFramePose(m_config.parent) *
                  m_config.mount;
    m_frame.stamp = p_now;
    m_frame.frame = getName();
    if (!m_source->capture(*this, m_frame))
    {
        return false;
    }
    m_frame.sequence = countSamples() + 1U;
    m_frame.valid = true;

    if (m_config.noise > 0.0 &&
        m_frame.rgb.getFormat() != PixelFormat::Depth32F)
    {
        double const sigma = m_config.noise * 255.0;
        for (std::uint8_t& channel : m_frame.rgb.getBytes())
        {
            double const noisy = m_random.normal(channel, sigma);
            channel = static_cast<std::uint8_t>(std::clamp(noisy, 0.0, 255.0));
        }
    }

    frames(m_frame);

    compages::world::Entity holder = m_config.parent.empty()
                                         ? p_robot.getRoot()
                                         : p_robot.getLink(m_config.parent);
    if (holder)
    {
        CameraReading reading;
        static_cast<Measurement&>(reading) =
            static_cast<Measurement const&>(m_frame);
        reading.pose = m_frame.pose;
        reading.width = m_frame.intrinsics.width;
        reading.height = m_frame.intrinsics.height;
        holder.set(std::move(reading));
    }
    return true;
}

} // namespace robotik
