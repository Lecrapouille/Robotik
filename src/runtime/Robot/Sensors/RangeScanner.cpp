// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Sensors/RangeScanner.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The angle of the first beam and the angle between two beams of a fan.
//! A full turn does not repeat its first beam at the end.
static std::pair<double, double> fanAngles(RangeScannerDesc const& p_config)
{
    if (p_config.beams <= 1U)
    {
        return { 0.0, 0.0 };
    }
    double const fov = p_config.field_of_view.value();
    bool const full_turn = fov >= 2.0 * std::numbers::pi - 1e-9;
    double const increment =
        fov / (full_turn ? p_config.beams : p_config.beams - 1U);
    return { -0.5 * fov, increment };
}

// -----------------------------------------------------------------------------
RangeScanner::RangeScanner(std::string p_name, RangeScannerDesc p_config)
    : TypedSensor(std::move(p_name), p_config.frequency, p_config.latency),
      m_config(std::move(p_config))
{
    m_config.beams = std::max(m_config.beams, 1U);
    m_config.noise.min = std::max(m_config.noise.min, Length(0.0));
    m_config.noise.max = std::min(m_config.noise.max, m_config.max_range);
}

// -----------------------------------------------------------------------------
Result<void> RangeScanner::prepare(RobotRuntime const& p_robot)
{
    std::optional<LinkRef> const link =
        p_robot.robot().findLink(m_config.parent);
    if (!link)
    {
        return failure("Range scanner '" + getName() + "': unknown link '" +
                       m_config.parent + "'");
    }
    m_link = *link;
    return TypedSensor::prepare(p_robot);
}

// -----------------------------------------------------------------------------
void RangeScanner::shape(RangeScanReading& p_scan) const
{
    auto const [angle_min, increment] = fanAngles(m_config);
    p_scan.ranges.assign(m_config.beams, Lengthf(0.0f));
    p_scan.angle_min = Radians(angle_min);
    p_scan.increment = Radians(increment);
    p_scan.max_range = m_config.max_range;
}

// -----------------------------------------------------------------------------
bool RangeScanner::simulate(RobotRuntime const& p_robot,
                            RangeScanReading& p_scan) noexcept
{
    Pose const pose = p_robot.getTrueWorldPose(m_link) * m_config.mount;
    double const max_range = m_config.max_range.value();
    auto const [angle_min, increment] = fanAngles(m_config);

    // The physics, then the objects the scene draws without physics.
    PhysicsWorld const* physics = p_robot.getPhysics();
    p_scan.ranges.resize(m_config.beams); // shaped: no allocation
    for (std::uint32_t i = 0; i < m_config.beams; ++i)
    {
        double const angle = angle_min + i * increment;
        Vector3 const direction =
            pose.rotation * Vector3(std::cos(angle), std::sin(angle), 0.0);
        double range = max_range;
        if (physics != nullptr)
        {
            range = std::min(
                range,
                physics->raycast(pose.position, direction, Length(max_range))
                    .value_or(Length(max_range))
                    .value());
        }
        if (m_query)
        {
            range =
                std::min(range,
                         m_query(pose.position, direction, Length(max_range))
                             .value_or(Length(max_range))
                             .value());
        }
        // A miss stays at max_range: nothing was there to be noisy about.
        if (range < max_range)
        {
            range = applyNoise(m_config.noise, Length(range), m_random).value();
        }
        p_scan.ranges[i] = Lengthf(static_cast<float>(range));
    }
    p_scan.angle_min = Radians(angle_min);
    p_scan.increment = Radians(increment);
    p_scan.max_range = m_config.max_range;
    return true;
}

} // namespace robotik
