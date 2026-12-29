// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Mobility/WheelOdometry.hpp"
#include "RobotIK/Common/Mobility/WheelLayout.hpp"

#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
void WheelOdometry::reset(Pose const& p_pose) noexcept
{
    m_state = BaseState{ p_pose, Twist{} };
    m_velocity = {};
}

// -----------------------------------------------------------------------------
void WheelOdometry::update(PlanarVelocity const& p_velocity,
                           Seconds p_dt) noexcept
{
    // World axes at the middle of the period, then the exact arc.
    double const mid = yaw(m_state.pose.rotation).value() +
                       p_velocity.yaw.value() * p_dt.value() / 2.0;
    double const c = std::cos(mid);
    double const s = std::sin(mid);
    m_state.pose = integrate(m_state.pose, p_velocity, p_dt);
    m_state.twist.linear = { LinearVelocity(p_velocity.forward.value() * c -
                                            p_velocity.lateral.value() * s),
                             LinearVelocity(p_velocity.forward.value() * s +
                                            p_velocity.lateral.value() * c),
                             LinearVelocity{} };
    m_state.twist.angular = {};
    m_state.twist.angular.z = p_velocity.yaw;
    m_velocity = p_velocity;
}

// -----------------------------------------------------------------------------
void WheelOdometry::correct(Pose const& p_pose) noexcept
{
    m_state.pose = p_pose;
}

} // namespace robotik
