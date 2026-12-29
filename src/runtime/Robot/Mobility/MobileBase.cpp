// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
MobileBase::MobileBase(std::string p_name,
                       WheelLayout const& p_layout,
                       std::vector<std::string> p_joints,
                       Limits const& p_limits)
    : Actuator(std::move(p_name)),
      m_layout(p_layout),
      m_names(std::move(p_joints)),
      m_limits(p_limits)
{
}

// -----------------------------------------------------------------------------
Result<void> MobileBase::bind(Robot& p_robot)
{
    if (m_names.size() != m_layout.countWheels())
    {
        return failure("Mobile base '" + getName() +
                       "': " + std::to_string(m_layout.countWheels()) +
                       " wheels need as many joints, not " +
                       std::to_string(m_names.size()));
    }
    m_set = &p_robot.getJoints();
    m_joints.clear();
    for (std::string const& name : m_names)
    {
        JointId const id = m_set->find(name);
        if (id == NO_JOINT || m_set->isPrismatic(id))
        {
            return failure("Mobile base '" + getName() +
                           "': no revolute joint '" + name + "'");
        }
        // A joint keeps its first guard: a second owner would be ignored
        // in silence, and two skills would drive the same wheel.
        if (m_set->getGuard(id) != NO_RESOURCE)
        {
            return failure("Mobile base '" + getName() + "': joint '" + name +
                           "' is already driven by another actuator");
        }
        m_joints.push_back(id);
    }
    ResourceId const resource = p_robot.getActuators().getResource(*this);
    for (JointId const id : m_joints)
    {
        m_set->guard(id, p_robot.getResources(), resource);
    }
    return {};
}

// -----------------------------------------------------------------------------
PlanarVelocity MobileBase::drive(PlanarVelocity const& p_velocity)
{
    double forward = p_velocity.forward.value();
    double lateral = p_velocity.lateral.value();
    double turn = p_velocity.yaw.value();
    // Cut the speed, not each axis: the base keeps its direction.
    double const speed = std::hypot(forward, lateral);
    double const max_speed = m_limits.speed.value();
    if (max_speed > 0.0 && speed > max_speed)
    {
        forward *= max_speed / speed;
        lateral *= max_speed / speed;
    }
    double const max_turn = m_limits.turn.value();
    if (max_turn > 0.0)
    {
        turn = std::clamp(turn, -max_turn, max_turn);
    }
    std::span<AngularVelocity> const speeds(m_speeds.data(), m_joints.size());
    m_layout.toWheelSpeeds({ LinearVelocity(forward),
                             LinearVelocity(lateral),
                             AngularVelocity(turn) },
                           speeds);
    limitWheelSpeeds(speeds, m_limits.wheel);
    for (std::size_t i = 0; i < m_joints.size(); ++i)
    {
        m_set->spin(m_joints[i], speeds[i].value());
    }
    // What the wheels give: the part a differential cannot make is gone.
    m_command = m_layout.toBaseVelocity(speeds);
    return m_command;
}

// -----------------------------------------------------------------------------
void MobileBase::stop()
{
    for (JointId const id : m_joints)
    {
        m_set->spin(id, 0.0);
    }
    m_speeds.fill(AngularVelocity{});
    m_command = {};
}

// -----------------------------------------------------------------------------
void MobileBase::disable(Robot& /*p_robot*/) noexcept
{
    for (JointId const id : m_joints)
    {
        m_set->release(id);
    }
    m_command = {};
}

// -----------------------------------------------------------------------------
PlanarVelocity MobileBase::getVelocity() const
{
    std::array<AngularVelocity, WheelLayout::MAX_WHEELS> measured{};
    for (std::size_t i = 0; i < m_joints.size(); ++i)
    {
        measured[i] = AngularVelocity(m_set->getVelocity(m_joints[i]));
    }
    return m_layout.toBaseVelocity(
        std::span<AngularVelocity const>(measured.data(), m_joints.size()));
}

} // namespace robotik
