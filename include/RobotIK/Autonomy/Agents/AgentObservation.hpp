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
//! @par Contract
//! - Promises: plain data; the environment gives the numbers their meaning.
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
//! robotik::AgentAction action = agent.update(obs, Seconds(0.01));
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
