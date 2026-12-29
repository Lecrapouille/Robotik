// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"

#include <cmath>
#include <span>
#include <stdexcept>

namespace robotik
{

namespace
{
//! Weight of a wheel without torque in the fit of the base velocity: small,
//! so that the wheels that push decide, but above zero, so that a base
//! whose pushing wheels cannot decide alone keeps a defined motion.
constexpr double FREE_WEIGHT = 1e-4;
} // namespace

// -----------------------------------------------------------------------------
KinematicBase::KinematicBase(WheelLayout const& p_layout,
                             std::vector<std::string> p_joints,
                             Seconds p_time_constant)
    : m_layout(p_layout),
      m_names(std::move(p_joints)),
      m_time_constant(p_time_constant)
{
    if (m_names.size() != m_layout.countWheels())
    {
        throw std::invalid_argument(
            "KinematicBase: one joint per wheel is needed");
    }
}

// -----------------------------------------------------------------------------
void KinematicBase::setLayout(WheelLayout const& p_layout)
{
    if (p_layout.countWheels() != m_layout.countWheels())
    {
        throw std::invalid_argument(
            "KinematicBase: the new layout has another number of wheels");
    }
    m_layout = p_layout;
}

// -----------------------------------------------------------------------------
void KinematicBase::attach(RobotIo& p_robot)
{
    for (std::size_t i = 0; i < m_names.size(); ++i)
    {
        m_joints[i] = p_robot.requireRevolute(m_names[i]);
    }
}

// -----------------------------------------------------------------------------
void KinematicBase::reset(RobotIo& p_robot)
{
    m_speeds.fill(AngularVelocity{});
    m_state = p_robot.getTrueBase();
    m_state.twist = {};
    for (std::size_t i = 0; i < m_names.size(); ++i)
    {
        p_robot.measureJoint(m_joints[i],
                             Radians(p_robot.getPosition(m_joints[i].id)),
                             AngularVelocity{});
    }
    p_robot.measureBase(m_state);
}

// -----------------------------------------------------------------------------
void KinematicBase::write(RobotIo& p_robot, Seconds p_dt) noexcept
{
    std::size_t const count = m_names.size();
    double const tau = m_time_constant.value();
    double const blend = tau > 0.0 ? 1.0 - std::exp(-p_dt.value() / tau) : 1.0;
    bool free = false;
    for (std::size_t i = 0; i < count; ++i)
    {
        JointId const id = m_joints[i].id;
        JointMode const mode = p_robot.getMode(id);
        if (mode == JointMode::Disabled || mode == JointMode::Effort)
        {
            // No torque: the wheel turns as the base rolls (found below).
            m_weights[i] = FREE_WEIGHT;
            free = true;
            continue;
        }
        double const target =
            mode == JointMode::Velocity ? p_robot.getTarget(id) : 0.0;
        m_weights[i] = 1.0;
        m_speeds[i] += AngularVelocity(blend * (target - m_speeds[i].value()));
    }
    std::span<AngularVelocity> const speeds(m_speeds.data(), count);
    PlanarVelocity const v = m_layout.toBaseVelocity(
        speeds, std::span<double const>(m_weights.data(), count));
    if (free)
    {
        // The free wheels roll with the base.
        std::array<AngularVelocity, WheelLayout::MAX_WHEELS> rolled{};
        m_layout.toWheelSpeeds(v, std::span(rolled.data(), count));
        for (std::size_t i = 0; i < count; ++i)
        {
            if (m_weights[i] < 1.0)
            {
                m_speeds[i] = rolled[i];
            }
        }
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        p_robot.measureJoint(m_joints[i],
                             Radians(p_robot.getPosition(m_joints[i].id)) +
                                 m_speeds[i] * p_dt,
                             m_speeds[i]);
    }

    // World velocity at the middle of the step, then the exact arc.
    double const mid =
        yaw(m_state.pose.rotation).value() + v.yaw.value() * p_dt.value() / 2.0;
    double const c = std::cos(mid);
    double const s = std::sin(mid);
    m_state.pose = integrate(m_state.pose, v, p_dt);
    m_state.twist.linear = {
        LinearVelocity(v.forward.value() * c - v.lateral.value() * s),
        LinearVelocity(v.forward.value() * s + v.lateral.value() * c),
        LinearVelocity{}
    };
    m_state.twist.angular = {};
    m_state.twist.angular.z = v.yaw;
    // Now, before any robot reads: a robot carried by this base sees the
    // pose of this step.
    p_robot.measureBase(m_state);
}

// -----------------------------------------------------------------------------
void KinematicBase::read(RobotIo& p_robot) noexcept
{
    p_robot.measureBase(m_state);
}

} // namespace robotik
