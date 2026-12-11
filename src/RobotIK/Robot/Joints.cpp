// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Joints.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#define DEFAULT_SLEW_RATE 1.0

//! Time for a tracked joint without an acceleration limit to brake from its
//! largest speed, when its reference is no longer given: the same rise time
//! as the cautious limits of the planner (DEFAULT_RISE_TIME, MotionLimits.hpp).
static constexpr double BRAKE_RISE_TIME = 0.4;

namespace robotik
{

// -----------------------------------------------------------------------------
JointId
JointSet::append(std::string p_name, JointType p_type, Bounds const& p_bounds)
{
    if (find(p_name) != NO_JOINT)
    {
        throw std::invalid_argument("Duplicated joint '" + p_name + "'");
    }
    m_names.push_back(std::move(p_name));
    m_gains.emplace_back();
    m_homes.push_back(0.0);
    m_types.push_back(p_type);
    m_modes.push_back(JointMode::Disabled);
    m_bounds.push_back(p_bounds);
    m_positions.push_back(0.0);
    m_velocities.push_back(0.0);
    m_efforts.push_back(0.0);
    m_targets.push_back(0.0);
    m_references.push_back(0.0);
    m_reference_velocities.push_back(0.0);
    m_reference_accelerations.push_back(0.0);
    m_track_ages.push_back(0.0);
    m_track_periods.push_back(0.0);
    m_biases.push_back(0.0);
    // The matrix is rebuilt at each add: joints are added at load only.
    m_mass_matrix.assign(m_names.size() * m_names.size(), 0.0);
    m_guards.push_back(NO_RESOURCE);
    return static_cast<JointId>(m_names.size() - 1U);
}

// -----------------------------------------------------------------------------
Revolute JointSet::add(std::string p_name,
                       RevoluteLimits const& p_limits,
                       bool p_continuous)
{
    return { append(std::move(p_name),
                    p_continuous ? JointType::Continuous : JointType::Revolute,
                    { p_limits.lower.value(),
                      p_limits.upper.value(),
                      p_limits.velocity.value(),
                      p_limits.acceleration.value(),
                      p_limits.jerk.value(),
                      p_limits.effort.value() }) };
}

// -----------------------------------------------------------------------------
Prismatic JointSet::add(std::string p_name, PrismaticLimits const& p_limits)
{
    return { append(std::move(p_name),
                    JointType::Prismatic,
                    { p_limits.lower.value(),
                      p_limits.upper.value(),
                      p_limits.velocity.value(),
                      p_limits.acceleration.value(),
                      p_limits.jerk.value(),
                      p_limits.effort.value() }) };
}

// -----------------------------------------------------------------------------
JointId JointSet::find(std::string_view p_name) const
{
    auto const found = std::ranges::find(m_names, p_name);
    return found == m_names.end()
               ? NO_JOINT
               : static_cast<JointId>(found - m_names.begin());
}

// -----------------------------------------------------------------------------
JointId JointSet::require(std::string_view p_name) const
{
    JointId const id = find(p_name);
    if (id == NO_JOINT)
    {
        throw std::invalid_argument("Unknown joint '" + std::string(p_name) +
                                    "'");
    }
    return id;
}

// -----------------------------------------------------------------------------
Revolute JointSet::requireRevolute(JointId p_id) const
{
    if (p_id >= countJoints() || m_types[p_id] == JointType::Prismatic)
    {
        throw std::invalid_argument("Joint " + std::to_string(p_id) +
                                    " is not revolute");
    }
    return { p_id };
}

// -----------------------------------------------------------------------------
Prismatic JointSet::requirePrismatic(JointId p_id) const
{
    if (p_id >= countJoints() || m_types[p_id] != JointType::Prismatic)
    {
        throw std::invalid_argument("Joint " + std::to_string(p_id) +
                                    " is not prismatic");
    }
    return { p_id };
}

// -----------------------------------------------------------------------------
Revolute JointSet::requireRevolute(std::string_view p_name) const
{
    return requireRevolute(require(p_name));
}

// -----------------------------------------------------------------------------
Prismatic JointSet::requirePrismatic(std::string_view p_name) const
{
    return requirePrismatic(require(p_name));
}

// -----------------------------------------------------------------------------
void JointSet::place(JointId p_id, double p_position)
{
    m_positions[p_id] = p_position;
    m_velocities[p_id] = 0.0;
    m_efforts[p_id] = 0.0;
    m_references[p_id] = p_position;
    m_reference_velocities[p_id] = 0.0;
    m_reference_accelerations[p_id] = 0.0;
    m_track_ages[p_id] = 0.0;
    m_track_periods[p_id] = 0.0;
    m_targets[p_id] = p_position;
    m_modes[p_id] = JointMode::Position;
}

// -----------------------------------------------------------------------------
void JointSet::moveTo(JointId p_id, double p_position)
{
    checkWrite(p_id);
    if (m_modes[p_id] == JointMode::Track)
    {
        // The rate limiter starts from the last reference: no jump.
    }
    else if (m_modes[p_id] != JointMode::Position)
    {
        m_references[p_id] = m_positions[p_id];
    }
    m_modes[p_id] = JointMode::Position;
    m_targets[p_id] = p_position;
}

// -----------------------------------------------------------------------------
void JointSet::follow(JointId p_id,
                      double p_position,
                      double p_velocity,
                      double p_acceleration)
{
    checkWrite(p_id);
    if (m_modes[p_id] == JointMode::Track && m_track_ages[p_id] > 0.0)
    {
        // The time between two references: past it, the joint brakes.
        m_track_periods[p_id] = m_track_ages[p_id];
    }
    else if (m_modes[p_id] != JointMode::Track)
    {
        m_track_periods[p_id] = 0.0;
    }
    m_track_ages[p_id] = 0.0;
    m_modes[p_id] = JointMode::Track;
    m_targets[p_id] = p_position;
    m_references[p_id] = p_position;
    m_reference_velocities[p_id] = p_velocity;
    m_reference_accelerations[p_id] = p_acceleration;
}

// -----------------------------------------------------------------------------
void JointSet::moveTo(std::span<double const> p_positions)
{
    if (p_positions.size() != countJoints())
    {
        throw std::invalid_argument(
            "moveTo: " + std::to_string(p_positions.size()) +
            " positions given for " + std::to_string(countJoints()) +
            " joints");
    }
    for (JointId id = 0; id < p_positions.size(); ++id)
    {
        moveTo(id, p_positions[id]);
    }
}

// -----------------------------------------------------------------------------
void JointSet::spin(JointId p_id, double p_velocity)
{
    checkWrite(p_id);
    m_modes[p_id] = JointMode::Velocity;
    m_targets[p_id] = p_velocity;
}

// -----------------------------------------------------------------------------
void JointSet::push(JointId p_id, double p_effort)
{
    checkWrite(p_id);
    m_modes[p_id] = JointMode::Effort;
    m_targets[p_id] = p_effort;
}

// -----------------------------------------------------------------------------
void JointSet::hold(JointId p_id)
{
    moveTo(p_id, m_positions[p_id]);
}

// -----------------------------------------------------------------------------
void JointSet::hold()
{
    for (JointId id = 0; id < m_names.size(); ++id)
    {
        hold(id);
    }
}

// -----------------------------------------------------------------------------
void JointSet::release(JointId p_id)
{
    checkWrite(p_id);
    m_modes[p_id] = JointMode::Disabled;
    m_targets[p_id] = 0.0;
}

// -----------------------------------------------------------------------------
bool JointSet::hasReached(JointId p_id,
                          double p_tolerance,
                          double p_speed) const
{
    return (m_modes[p_id] == JointMode::Position ||
            m_modes[p_id] == JointMode::Track) &&
           std::abs(m_positions[p_id] - m_targets[p_id]) <= p_tolerance &&
           std::abs(m_velocities[p_id]) <= p_speed;
}

// -----------------------------------------------------------------------------
double JointSet::feedforward(JointId p_id) const
{
    std::size_t const count = m_names.size();
    double const* row = m_mass_matrix.data() + p_id * count;
    double sum = 0.0;
    for (std::size_t j = 0; j < count; ++j)
    {
        if (m_modes[j] == JointMode::Track)
        {
            sum += row[j] * m_reference_accelerations[j];
        }
    }
    return sum;
}

// -----------------------------------------------------------------------------
void JointSet::brakeIfStale(JointId p_id, double p_dt)
{
    m_track_ages[p_id] += p_dt;
    double const period = m_track_periods[p_id];
    // A reference is given for the end of the step that follows it: older
    // than one step (half a control step of rounding), nobody gives it.
    if (!(period > 0.0) || m_track_ages[p_id] <= period + 0.5 * p_dt)
    {
        return;
    }
    double const velocity = m_reference_velocities[p_id];
    if (velocity == 0.0)
    {
        m_reference_accelerations[p_id] = 0.0;
        return;
    }
    Bounds const& bounds = m_bounds[p_id];
    double deceleration = bounds.acceleration;
    if (!(std::isfinite(deceleration) && deceleration > 0.0))
    {
        double const speed =
            std::isfinite(bounds.velocity) && bounds.velocity > 0.0
                ? bounds.velocity
                : DEFAULT_SLEW_RATE;
        deceleration = speed / BRAKE_RISE_TIME;
    }
    double const change = std::min(std::abs(velocity), deceleration * p_dt);
    double const next = velocity - std::copysign(change, velocity);
    m_references[p_id] += 0.5 * (velocity + next) * p_dt;
    m_targets[p_id] = m_references[p_id];
    m_reference_velocities[p_id] = next;
    m_reference_accelerations[p_id] = (next - velocity) / p_dt;
}

// -----------------------------------------------------------------------------
void JointSet::control(Seconds p_dt)
{
    double const dt = p_dt.value();
    std::size_t const count = m_names.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        Bounds const& bounds = m_bounds[i];
        JointGains const& gains = m_gains[i];
        double effort = 0.0;
        switch (m_modes[i])
        {
            case JointMode::Disabled:
                m_references[i] = m_positions[i];
                break;
            case JointMode::Position:
            {
                // Slewing the reference avoids a torque step on a new target.
                if (std::isinf(gains.speed_ratio))
                {
                    m_references[i] = m_targets[i];
                }
                else
                {
                    double const speed =
                        std::isfinite(bounds.velocity)
                            ? bounds.velocity * gains.speed_ratio
                            : DEFAULT_SLEW_RATE;
                    double const step = speed * dt;
                    m_references[i] +=
                        std::clamp(m_targets[i] - m_references[i], -step, step);
                }
                effort = gains.kp * (m_references[i] - m_positions[i]) -
                         gains.kd * m_velocities[i];
                break;
            }
            case JointMode::Track:
                brakeIfStale(static_cast<JointId>(i), dt);
                // Feedforward: the effort the planned accelerations of all
                // the tracked joints need (mass matrix), so the PD only
                // corrects what the model misses.
                effort =
                    feedforward(static_cast<JointId>(i)) +
                    gains.kp * (m_references[i] - m_positions[i]) +
                    gains.kd * (m_reference_velocities[i] - m_velocities[i]);
                break;
            case JointMode::Velocity:
                m_references[i] = m_positions[i];
                effort = gains.velocity_kp * (m_targets[i] - m_velocities[i]);
                break;
            case JointMode::Effort:
                m_references[i] = m_positions[i];
                effort = m_targets[i];
                break;
        }
        // Gravity and Coriolis compensation, as a drive does; a released
        // joint is free: no effort at all.
        if (m_modes[i] != JointMode::Disabled)
        {
            effort += m_biases[i];
        }
        m_efforts[i] = std::clamp(effort, -bounds.effort, bounds.effort);
    }
}

// -----------------------------------------------------------------------------
JointPosture postureOf(JointSet const& p_joints,
                       std::span<double const> p_positions)
{
    JointPosture posture;
    std::size_t const count =
        std::min(p_joints.countJoints(), p_positions.size());
    for (JointId id = 0; id < count; ++id)
    {
        if (p_joints.isPrismatic(id))
        {
            posture.lengths[p_joints.getName(id)] = Length(p_positions[id]);
        }
        else
        {
            posture.angles[p_joints.getName(id)] = Radians(p_positions[id]);
        }
    }
    return posture;
}

} // namespace robotik
