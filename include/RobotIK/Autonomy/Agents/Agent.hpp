// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Agent.hpp
/// Describes how a controller receives measurements and returns commands. These
/// values are called an observation and an action.
///
/// A fly brain, a reinforcement-learning policy, a classical controller or a
/// scripted player all share this surface. None of them sees MuJoCo, Compages
/// or the files that built the world.
///
/// @par Contract
/// - Promises: an agent sees only its @ref robotik::Observation.
/// - Expects: @c update at each step, with the time since the last one.
#pragma once

#include "RobotIK/Common/Math.hpp"

#include <vector>

namespace robotik
{

// ****************************************************************************
/// Flat command vector produced by an @ref Agent.
///
/// The meaning of each value is set by the environment that reads it (its
/// action @ref Space): joint targets, wheel speeds, a gripper command... The
/// agent only fills numbers in the right order.
///
/// @code
/// robotik::Action action;
/// action.values = { 0.2f, -0.1f, 1.0f }; // e.g. dx, dy, close gripper
/// @endcode
// ****************************************************************************
struct Action
{
    /// Command values, in the order of the action space.
    std::vector<float> values;
};

// ****************************************************************************
/// Timestamped sensor vector handed to an @ref Agent.
///
/// The order of @ref values follows the observation @ref Space of the
/// environment (for example joint angles, then the target position).
///
/// @code
/// robotik::Observation obs;
/// obs.timestamp = Seconds(0.5);
/// obs.values = { q0, q1, target_x, target_y };
/// robotik::Action action = agent.update(obs, Seconds(0.01));
/// @endcode
// ****************************************************************************
struct Observation
{
    /// Simulated time when the values were measured.
    Seconds timestamp{};
    /// Measured values, in the order of the observation space.
    std::vector<float> values;
};

// ****************************************************************************
/// Closed-loop decision, one step at a time.
///
/// Derive from it and implement @ref update. The caller gives the agent what
/// it sees and the time since the last call, and applies the returned action.
///
/// @code
/// class Proportional : public robotik::Agent
/// {
/// public:
///     robotik::Action update(robotik::Observation const& p_obs, Seconds)
///     override
///     {
///         float const error = p_obs.values[1] - p_obs.values[0];
///         return robotik::Action{ { 2.0f * error } };
///     }
/// };
/// @endcode
// ****************************************************************************
class Agent
{
public:

    virtual ~Agent() = default;

    // ------------------------------------------------------------------------
    /// Decides the next action.
    /// @param p_observation What the agent sees now.
    /// @param p_dt Time since the previous call.
    /// @return The command to apply until the next call.
    // ------------------------------------------------------------------------
    virtual Action update(Observation const& p_observation, Seconds p_dt) = 0;
};

} // namespace robotik
