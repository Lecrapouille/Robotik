// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/MotionMeter.hpp"

#include "RobotIK/Robot/Joints.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// ----------------------------------------------------------------------------
void MotionMeter::reset()
{
    m_velocity.clear();
    m_acceleration.clear();
    m_jerk.clear();
    m_tracking_error.clear();
    m_time = 0.0;
    m_updates = 0;
    m_max_acceleration = 0.0;
    m_max_jerk = 0.0;
    m_max_tracking_error = 0.0;
}

// ----------------------------------------------------------------------------
void MotionMeter::reserve(std::size_t p_joints)
{
    m_velocity.reserve(p_joints);
    m_acceleration.reserve(p_joints);
    m_jerk.reserve(p_joints);
    m_tracking_error.reserve(p_joints);
}

// ----------------------------------------------------------------------------
void MotionMeter::update(JointSet const& p_joints, Seconds p_time)
{
    std::size_t const size = p_joints.countJoints();
    double const now = p_time.value();
    if (m_velocity.size() != size)
    {
        reset();
        m_velocity.assign(size, 0.0);
        m_acceleration.assign(size, 0.0);
        m_jerk.assign(size, 0.0);
        m_tracking_error.assign(size, 0.0);
    }
    else if (m_updates > 0U && !(now > m_time))
    {
        return;
    }
    double const dt = now - m_time;
    double const alpha = dt / (FILTER.value() + dt);
    bool const derive = m_updates > 0U;
    bool const count = m_updates > 1U;
    for (JointId id = 0; id < size; ++id)
    {
        double const velocity = p_joints.getVelocity(id);
        if (derive)
        {
            double const raw = (velocity - m_velocity[id]) / dt;
            double const before = m_acceleration[id];
            m_acceleration[id] += alpha * (raw - before);
            // The first acceleration starts from zero: no jerk from it.
            double const change =
                m_updates > 1U ? (m_acceleration[id] - before) / dt : 0.0;
            m_jerk[id] += alpha * (change - m_jerk[id]);
        }
        m_velocity[id] = velocity;
        bool const tracked = p_joints.getMode(id) == JointMode::Track;
        m_tracking_error[id] =
            tracked
                ? std::abs(p_joints.getTarget(id) - p_joints.getPosition(id))
                : 0.0;
        m_max_tracking_error =
            std::max(m_max_tracking_error, m_tracking_error[id]);
        if (count)
        {
            m_max_acceleration =
                std::max(m_max_acceleration, std::abs(m_acceleration[id]));
            m_max_jerk = std::max(m_max_jerk, std::abs(m_jerk[id]));
        }
    }
    m_time = now;
    ++m_updates;
}

} // namespace robotik
