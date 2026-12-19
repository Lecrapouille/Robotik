// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Agent.hpp
//! Describes how a controller receives measurements and returns commands. These
//! values are called an observation (AgentObservation.hpp) and an
//! action (AgentAction.hpp).
//!
//! A fly brain, a reinforcement-learning policy, a classical controller or a
//! scripted player all share this surface. None of them sees MuJoCo, Compages
//! or the files that built the world.
//!
//! An agent is the decision of one robot, as numbers in and numbers out (a
//! learned policy, a simulated brain). It is not a person of a story: the
//! people that move and talk in a scenario are actors (Simulation/Story/).
//!
//! @par Contract
//! - Promises: an agent sees only its @ref robotik::AgentObservation; it
//!   writes its command into the memory of the caller and allocates nothing
//!   for it, so it can run in the control period of a robot.
//! - Expects: @c update at each step, with the time since the last one, and
//!   an output already sized to the action space.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Agents/AgentAction.hpp"
#include "RobotIK/Autonomy/Agents/AgentObservation.hpp"
#include "RobotIK/Common/Math.hpp"

#include <span>

namespace robotik
{

// ****************************************************************************
//! Closed-loop decision, one step at a time.
//!
//! Derive from it and implement @ref update. The caller gives the agent what
//! it sees, the time since the last call and the memory of the command; the
//! agent fills this memory, and the caller applies it.
//!
//! Why the output is an argument: a returned list of numbers would be
//! allocated at each step. The caller sizes its @ref robotik::AgentAction
//! once, before the loop, and lends its values at each step.
//!
//! @code
//! class Proportional : public robotik::Agent
//! {
//! public:
//!     void update(robotik::AgentObservation const& p_obs, Seconds,
//!                 std::span<float> p_action) override
//!     {
//!         float const error = p_obs.values[1] - p_obs.values[0];
//!         p_action[0] = 2.0f * error;
//!     }
//! };
//!
//! robotik::AgentAction action;
//! action.values.resize(1); // once, the size of the action space
//! agent.update(observation, Seconds(0.01), action.values); // each step
//! @endcode
// ****************************************************************************
class Agent
{
public:

    virtual ~Agent() = default;

    // ------------------------------------------------------------------------
    //! Decides the next action.
    //! @param p_observation What the agent sees now.
    //! @param p_dt Time since the previous call.
    //! @param p_action Receives the command to apply until the next call, in
    //!   the order of the action space. Its size is the one of the space: an
    //!   agent writes each value and never keeps the span after the call.
    // ------------------------------------------------------------------------
    virtual void update(AgentObservation const& p_observation,
                        Seconds p_dt,
                        std::span<float> p_action) = 0;
};

} // namespace robotik
