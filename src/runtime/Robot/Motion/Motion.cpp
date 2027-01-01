// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/Motion.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "TimeLaw.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Speed, acceleration and jerk limits of joint @p_id, in its base unit.
// ----------------------------------------------------------------------------
static void readJointLimits(JointSet const& p_joints,
                            JointId p_id,
                            double& p_velocity,
                            double& p_acceleration,
                            double& p_jerk)
{
    if (p_joints.isPrismatic(p_id))
    {
        auto const l = p_joints.limits(p_joints.requirePrismatic(p_id));
        p_velocity = l.velocity.value();
        p_acceleration = l.acceleration.value();
        p_jerk = l.jerk.value();
    }
    else
    {
        auto const l = p_joints.limits(p_joints.requireRevolute(p_id));
        p_velocity = l.velocity.value();
        p_acceleration = l.acceleration.value();
        p_jerk = l.jerk.value();
    }
}

// ----------------------------------------------------------------------------
//! True for a finite, positive limit.
// ----------------------------------------------------------------------------
static bool isSet(double p_limit)
{
    return std::isfinite(p_limit) && p_limit > 0.0;
}

// ----------------------------------------------------------------------------
MotionLimits limitsOf(JointSet const& p_joints, double p_speed_scale)
{
    MotionLimits limits;
    detail::readLimits(p_joints, p_speed_scale, limits);
    return limits;
}

// ----------------------------------------------------------------------------
void detail::readLimits(JointSet const& p_joints,
                        double p_speed_scale,
                        MotionLimits& p_limits)
{
    MotionLimits& limits = p_limits;
    limits.estimated.clear();
    limits.speed_scale = p_speed_scale;
    std::size_t const count = p_joints.countJoints();
    limits.velocity.resize(count);
    limits.acceleration.resize(count);
    limits.jerk.resize(count);
    double const rise = DEFAULT_RISE_TIME.value();
    for (JointId id = 0; id < count; ++id)
    {
        double velocity = 0.0;
        double acceleration = 0.0;
        double jerk = 0.0;
        readJointLimits(p_joints, id, velocity, acceleration, jerk);
        if (!isSet(velocity))
        {
            velocity = DEFAULT_JOINT_SPEED;
        }
        bool estimated = false;
        if (!isSet(acceleration))
        {
            acceleration = velocity / rise;
            estimated = true;
        }
        if (!isSet(jerk))
        {
            jerk = acceleration / rise;
            estimated = true;
        }
        limits.velocity[id] = velocity;
        limits.acceleration[id] = acceleration;
        limits.jerk[id] = jerk;
        if (estimated)
        {
            limits.estimated.push_back(id);
        }
    }
}

// ----------------------------------------------------------------------------
MotionState restingState(JointSet const& p_joints)
{
    std::size_t const count = p_joints.countJoints();
    MotionState state;
    state.position.resize(count);
    state.velocity.assign(count, 0.0);
    state.acceleration.assign(count, 0.0);
    for (JointId id = 0; id < count; ++id)
    {
        state.position[id] = isPositionMode(p_joints.mode(id))
                                 ? p_joints.target(id)
                                 : p_joints.position(id);
    }
    return state;
}

// ----------------------------------------------------------------------------
MotionState restingState(JointSet const& p_joints,
                         std::span<JointId const> p_ids)
{
    MotionState state;
    state.position.resize(p_ids.size());
    state.velocity.assign(p_ids.size(), 0.0);
    state.acceleration.assign(p_ids.size(), 0.0);
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        JointId const id = p_ids[i];
        state.position[i] = isPositionMode(p_joints.mode(id))
                                ? p_joints.target(id)
                                : p_joints.position(id);
    }
    return state;
}

// ----------------------------------------------------------------------------
MotionState commandedState(JointSet const& p_joints,
                           std::span<JointId const> p_ids)
{
    MotionState state;
    detail::readCommandedState(p_joints, p_ids, state);
    return state;
}

// ----------------------------------------------------------------------------
void detail::readCommandedState(JointSet const& p_joints,
                                std::span<JointId const> p_ids,
                                MotionState& p_state)
{
    p_state.position.resize(p_ids.size());
    p_state.velocity.resize(p_ids.size());
    p_state.acceleration.resize(p_ids.size());
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        JointId const id = p_ids[i];
        p_state.position[i] = isPositionMode(p_joints.mode(id))
                                  ? p_joints.target(id)
                                  : p_joints.position(id);
        p_state.velocity[i] = p_joints.referenceVelocity(id);
        p_state.acceleration[i] = p_joints.referenceAcceleration(id);
    }
}

// ----------------------------------------------------------------------------
bool isAtRest(MotionState const& p_state)
{
    auto const still = [](double p_value) noexcept
    { return std::abs(p_value) < 1e-6; };
    return std::ranges::all_of(p_state.velocity, still) &&
           std::ranges::all_of(p_state.acceleration, still);
}

// ----------------------------------------------------------------------------
std::size_t countSamples(Motion const& p_motion)
{
    if (p_motion.joints == 0U)
    {
        return 0U;
    }
    return p_motion.positions.size() / p_motion.joints;
}

// ----------------------------------------------------------------------------
void sample(Motion const& p_motion, Seconds p_time, MotionState& p_state)
{
    std::size_t const n = p_motion.joints;
    if (p_state.position.size() != n)
    {
        p_state.position.resize(n);
        p_state.velocity.resize(n);
        p_state.acceleration.resize(n);
    }
    std::size_t const rows = countSamples(p_motion);
    if (rows == 0U)
    {
        return;
    }
    double const step = p_motion.step.value();
    double const t = std::clamp(p_time.value(), 0.0, p_motion.duration.value());
    auto k = static_cast<std::size_t>(t / step);
    if (rows == 1U || k + 1U >= rows)
    {
        std::size_t const last = (rows - 1U) * n;
        std::copy_n(p_motion.positions.begin() + static_cast<long>(last),
                    n,
                    p_state.position.begin());
        std::copy_n(p_motion.velocities.begin() + static_cast<long>(last),
                    n,
                    p_state.velocity.begin());
        std::copy_n(p_motion.accelerations.begin() + static_cast<long>(last),
                    n,
                    p_state.acceleration.begin());
        return;
    }
    // The last interval ends at the duration: it may be shorter than a step.
    double const t0 = static_cast<double>(k) * step;
    double const h = (k + 2U == rows) ? p_motion.duration.value() - t0 : step;
    double const u = h > 0.0 ? (t - t0) / h : 1.0;
    double const u2 = u * u;
    double const u3 = u2 * u;
    // Cubic Hermite basis and its derivative.
    double const h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    double const h10 = u3 - 2.0 * u2 + u;
    double const h01 = -2.0 * u3 + 3.0 * u2;
    double const h11 = u3 - u2;
    double const d00 = 6.0 * u2 - 6.0 * u;
    double const d10 = 3.0 * u2 - 4.0 * u + 1.0;
    double const d11 = 3.0 * u2 - 2.0 * u;
    std::size_t const a = k * n;
    std::size_t const b = a + n;
    for (std::size_t i = 0; i < n; ++i)
    {
        double const p0 = p_motion.positions[a + i];
        double const p1 = p_motion.positions[b + i];
        double const v0 = p_motion.velocities[a + i];
        double const v1 = p_motion.velocities[b + i];
        p_state.position[i] = h00 * p0 + h10 * h * v0 + h01 * p1 + h11 * h * v1;
        p_state.velocity[i] =
            h > 0.0 ? d00 * (p0 - p1) / h + d10 * v0 + d11 * v1 : v1;
        p_state.acceleration[i] = (1.0 - u) * p_motion.accelerations[a + i] +
                                  u * p_motion.accelerations[b + i];
    }
}

} // namespace robotik
