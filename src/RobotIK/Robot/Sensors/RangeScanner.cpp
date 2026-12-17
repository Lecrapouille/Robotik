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

namespace robotik
{

// -----------------------------------------------------------------------------
RangeScanner::RangeScanner(std::string p_name, RangeScannerDesc p_config)
    : Sensor(std::move(p_name), p_config.frequency),
      m_config(std::move(p_config))
{
    m_config.beams = std::max(m_config.beams, 1U);
    m_config.noise.min = std::max(m_config.noise.min, Length(0.0));
    m_config.noise.max = std::min(m_config.noise.max, m_config.max_range);
    m_scans.setLatency(m_config.latency);
}

// -----------------------------------------------------------------------------
void RangeScanner::restart()
{
    m_resolved = false;
    m_scans.clear();
}

// -----------------------------------------------------------------------------
void RangeScanner::deliver(Seconds p_now)
{
    (void)m_scans.advance(p_now);
}

// -----------------------------------------------------------------------------
void RangeScanner::prepare(RobotRuntime const& p_robot)
{
    m_link = p_robot.robot().requireLink(m_config.parent);
    m_resolved = true;
}

// -----------------------------------------------------------------------------
bool RangeScanner::sample(RobotRuntime const& p_robot, Seconds p_now)
{
    if (!m_resolved)
    {
        prepare(p_robot); // a sensor sampled without a prepared robot
    }
    Pose const pose = p_robot.getTrueWorldPose(m_link) * m_config.mount;
    double const max_range = m_config.max_range.value();
    double const fov = m_config.field_of_view.value();
    bool const full_turn = fov >= 2.0 * std::numbers::pi - 1e-9;
    double const increment =
        m_config.beams > 1
            ? fov / (full_turn ? m_config.beams : m_config.beams - 1)
            : 0.0;
    double const angle_min = m_config.beams > 1 ? -0.5 * fov : 0.0;

    // The physics, then the objects the scene draws without physics.
    PhysicsWorld const* physics = p_robot.getPhysics();
    SceneHooks const* scene = p_robot.getScene();
    RangeScanReading scan;
    scan.ranges.resize(m_config.beams);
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
        if (scene != nullptr)
        {
            range = std::min(
                range,
                scene->raycast(pose.position, direction, Length(max_range))
                    .value_or(Length(max_range))
                    .value());
        }
        // A miss stays at max_range: nothing was there to be noisy about.
        if (range < max_range)
        {
            range = applyNoise(m_config.noise, Length(range), m_random).value();
        }
        scan.ranges[i] = Lengthf(static_cast<float>(range));
    }
    scan.angle_min = Radians(angle_min);
    scan.increment = Radians(increment);
    scan.max_range = m_config.max_range;
    scan.stamp = p_now;
    scan.frame = getName();
    scan.sequence = countSamples() + 1U;
    scan.valid = true;
    m_scans.push(p_now, std::move(scan));
    return true;
}

} // namespace robotik
