// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Joints.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

static constexpr double DEFAULT_SLEW_RATE = 1.0;

//! Time for a tracked joint without an acceleration limit to brake from its
//! largest speed, when its reference is no longer given: the same rise time
//! as the cautious limits of the planner (DEFAULT_RISE_TIME, MotionLimits.hpp).
static constexpr double BRAKE_RISE_TIME = 0.4;

namespace robotik
{

// -----------------------------------------------------------------------------
std::uint32_t JointSet::nextOwner() noexcept
{
    static std::atomic<std::uint32_t> last{ 0U };
    std::uint32_t number = 0U;
    while (number == 0U) // zero is the owner of the empty handles
    {
        number = last.fetch_add(1U, std::memory_order_relaxed) + 1U;
    }
    return number;
}

// -----------------------------------------------------------------------------
JointId
JointSet::append(std::string p_name, JointType p_type, Bounds const& p_bounds)
{
    m_names.push_back(std::move(p_name));
    m_gains.emplace_back();
    m_homes.push_back(0.0);
    m_offsets.push_back(0.0);
    m_measured.push_back(0U);
    m_stopped.push_back(0U);
    m_types.push_back(p_type);
    m_modes.push_back(JointMode::Disabled);
    m_bounds.push_back(p_bounds);
    m_positions.push_back(0.0);
    m_velocities.push_back(0.0);
    m_efforts.push_back(0.0);
    m_targets.push_back(0.0);
    m_references.push_back(0.0);
    m_move_speeds.push_back(std::numeric_limits<double>::infinity());
    m_reference_velocities.push_back(0.0);
    m_reference_accelerations.push_back(0.0);
    m_track_ages.push_back(0.0);
    m_track_periods.push_back(0.0);
    m_biases.push_back(0.0);
    m_faults.push_back("");
    // The matrix is rebuilt at each add: joints are added at load only.
    m_mass_matrix.assign(m_names.size() * m_names.size(), 0.0);
    m_guards.emplace_back();
    return static_cast<JointId>(m_names.size() - 1U);
}

// -----------------------------------------------------------------------------
void JointSet::guard(JointId p_id,
                     ResourceManager& p_resources,
                     ResourceId p_resource)
{
    m_arbiter = &p_resources;
    std::vector<ResourceId>& guards = m_guards[p_id];
    if (std::ranges::find(guards, p_resource) != guards.end())
    {
        return;
    }
    for (ResourceId const other : guards)
    {
        p_resources.overlap(p_resource, other);
    }
    guards.push_back(p_resource);
}

// -----------------------------------------------------------------------------
RobotIo JointSet::openIo(BaseState& p_base)
{
    return RobotIo(
        RobotIo::Joints{ m_names,
                         m_types,
                         m_modes,
                         m_targets,
                         m_efforts,
                         m_positions,
                         m_velocities,
                         m_mass_matrix,
                         m_biases,
                         m_faults,
                         m_owner,
                         m_offsets,
                         m_measured },
        p_base,
        [](void* p_joints, Seconds p_dt)
        { static_cast<JointSet*>(p_joints)->control(p_dt); },
        this);
}

// -----------------------------------------------------------------------------
ResourceId JointSet::findNarrowestGuard(JointId p_id) const
{
    auto const countGuarded = [this](ResourceId p_resource)
    {
        return std::ranges::count_if(
            m_guards,
            [p_resource](std::vector<ResourceId> const& p_guards)
            {
                return std::ranges::find(p_guards, p_resource) !=
                       p_guards.end();
            });
    };
    std::vector<ResourceId> const& guards = m_guards[p_id];
    return guards.empty() ? NO_RESOURCE
                          : *std::ranges::min_element(guards, {}, countGuarded);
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
void JointSet::place(JointId p_id, double p_position)
{
    m_positions[p_id] = p_position;
    m_velocities[p_id] = 0.0;
    m_efforts[p_id] = 0.0;
    rest(p_id, p_position);
}

// -----------------------------------------------------------------------------
void JointSet::rest(JointId p_id, double p_position) noexcept
{
    m_references[p_id] = p_position;
    m_reference_velocities[p_id] = 0.0;
    m_reference_accelerations[p_id] = 0.0;
    m_track_ages[p_id] = 0.0;
    m_track_periods[p_id] = 0.0;
    m_targets[p_id] = p_position;
    m_move_speeds[p_id] = std::numeric_limits<double>::infinity();
    m_modes[p_id] = JointMode::Position;
    m_stopped[p_id] = 0U;
}

// -----------------------------------------------------------------------------
void JointSet::forgetMeasures() noexcept
{
    std::ranges::fill(m_measured, std::uint8_t{ 0U });
}

// -----------------------------------------------------------------------------
JointSet::Measured JointSet::holdMeasured() noexcept
{
    for (JointId id = 0; id < countJoints(); ++id)
    {
        double const position = m_positions[id];
        if (m_measured[id] == 0U || !std::isfinite(position))
        {
            return { Placement::UNKNOWN, id };
        }
        double const margin = isPrismatic(id) ? 0.005 : 0.05;
        auto const [lower, upper] = range(id);
        // Without limits in the model, both are zero or infinite.
        if (lower < upper &&
            (position < lower - margin || position > upper + margin))
        {
            return { Placement::OUTSIDE, id };
        }
    }
    holdAt(m_positions);
    return {};
}

// -----------------------------------------------------------------------------
char const* JointSet::describe(Placement p_placement) noexcept
{
    switch (p_placement)
    {
        case Placement::UNKNOWN:
            return "a joint has no valid position";
        case Placement::OUTSIDE:
            return "a joint is outside its limits";
        case Placement::GOOD:
            break;
    }
    return "";
}

// -----------------------------------------------------------------------------
void JointSet::stand(JointId p_id, double p_position) noexcept
{
    if (m_modes[p_id] == JointMode::Disabled)
    {
        return;
    }
    bool const wheel = m_modes[p_id] == JointMode::Velocity;
    rest(p_id, p_position);
    if (wheel)
    {
        m_modes[p_id] = JointMode::Velocity;
        m_targets[p_id] = 0.0;
    }
}

// -----------------------------------------------------------------------------
void JointSet::holdAt(std::span<double const> p_positions) noexcept
{
    for (JointId id = 0; id < countJoints(); ++id)
    {
        stand(id, p_positions[id]);
    }
}

// -----------------------------------------------------------------------------
void JointSet::moveTo(JointId p_id, double p_position, double p_speed)
{
    checkWrite(p_id);
    m_stopped[p_id] = 0U;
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
    m_move_speeds[p_id] = std::max(p_speed, 0.0);
}

// -----------------------------------------------------------------------------
void JointSet::follow(JointId p_id,
                      double p_position,
                      double p_velocity,
                      double p_acceleration)
{
    checkWrite(p_id);
    m_stopped[p_id] = 0U;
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
void JointSet::spin(JointId p_id, double p_velocity)
{
    checkWrite(p_id);
    m_stopped[p_id] = 0U;
    m_modes[p_id] = JointMode::Velocity;
    m_targets[p_id] = p_velocity;
}

// -----------------------------------------------------------------------------
void JointSet::push(JointId p_id, double p_effort)
{
    checkWrite(p_id);
    m_stopped[p_id] = 0U;
    m_modes[p_id] = JointMode::Effort;
    m_targets[p_id] = p_effort;
}

// -----------------------------------------------------------------------------
void JointSet::hold(JointId p_id)
{
    moveTo(p_id, m_positions[p_id]);
}

// -----------------------------------------------------------------------------
void JointSet::stop(JointId p_id) noexcept
{
    JointMode const mode = m_modes[p_id];
    if (m_stopped[p_id] != 0U || mode == JointMode::Disabled ||
        mode == JointMode::Track || !std::isfinite(m_positions[p_id]))
    {
        return;
    }
    rest(p_id, m_positions[p_id]);
    m_stopped[p_id] = 1U;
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
    m_stopped[p_id] = 0U;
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
                double const usual = std::isinf(gains.speed_ratio)
                                         ? gains.speed_ratio
                                     : std::isfinite(bounds.velocity)
                                         ? bounds.velocity * gains.speed_ratio
                                         : DEFAULT_SLEW_RATE;
                double const speed = std::min(usual, m_move_speeds[i]);
                if (std::isinf(speed))
                {
                    m_references[i] = m_targets[i];
                }
                else
                {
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
Result<void> bindJoints(JointSet const& p_joints,
                        std::initializer_list<JointBinding> p_bindings)
{
    std::string wrong;
    for (JointBinding const& binding : p_bindings)
    {
        bool const slides = binding.slides != nullptr;
        JointId const id = p_joints.find(binding.name);
        if (id != NO_JOINT && p_joints.isPrismatic(id) == slides)
        {
            continue;
        }
        wrong += (wrong.empty() ? "'" : ", '") + std::string(binding.name) +
                 (id == NO_JOINT ? "' (missing)"
                  : slides       ? "' (it turns)"
                                 : "' (it slides)");
    }
    if (!wrong.empty())
    {
        return failure("joints that do not fit this robot: " + wrong);
    }
    for (JointBinding const& binding : p_bindings)
    {
        JointId const id = p_joints.find(binding.name);
        if (binding.slides != nullptr)
        {
            *binding.slides = p_joints.requirePrismatic(id);
        }
        else
        {
            *binding.turns = p_joints.requireRevolute(id);
        }
    }
    return success();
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
            posture.set(p_joints.name(id), Length(p_positions[id]));
        }
        else
        {
            posture.set(p_joints.name(id), Radians(p_positions[id]));
        }
    }
    return posture;
}

} // namespace robotik
