// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file AgentObservation.hpp
//! What an @ref robotik::Agent sees: a flat list of numbers in the order of
//! the observation space of its environment, with its time.
//!
//! It is the input of a policy, not a result of perception: a detection of
//! a camera is a @ref robotik::Detection (Perception/Detection.hpp).
//!
//! Why a list of numbers: a policy is trained on one fixed layout of numbers.
//! The environment builds this list from the sensors and the beliefs, in the
//! order of its observation space; the policy never names a joint or a camera.
//!
//! @par Contract
//! - Promises: plain data; the environment gives the numbers their meaning.
//! - Limits: the values carry no unit and no name; read them with the space
//!   of the environment that made them.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <vector>

namespace robotik
{

// ****************************************************************************
//! Timestamped sensor vector handed to an @ref Agent.
//!
//! The order of @ref values follows the observation @ref Space of the
//! environment (for example joint angles, then the target position).
//!
//! @code
//! robotik::AgentObservation obs;
//! obs.timestamp = Seconds(0.5);
//! obs.values = { q0, q1, target_x, target_y };
//! robotik::AgentAction action;
//! action.values.resize(2); // the size of the action space
//! agent.update(obs, Seconds(0.01), action.values);
//! @endcode
// ****************************************************************************
struct AgentObservation
{
    //! Simulated time when the values were measured.
    Seconds timestamp{};
    //! Measured values, in the order of the observation space.
    std::vector<float> values;
};

} // namespace robotik
