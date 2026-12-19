// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file AgentAction.hpp
//! The command an @ref robotik::Agent gives back: a flat list of numbers in
//! the order of the action space of its environment.
//!
//! Why a list of numbers: a learned policy (a neural network) or a simulated
//! brain works on vectors, not on joints and grippers. The environment says
//! what each number commands (its action space), so the same agent code runs
//! on any robot that has the same space.
//!
//! @par Contract
//! - Promises: plain data; the environment gives the numbers their meaning.
//! - Limits: the caller sizes @c values once, before the loop, and lends
//!   them to @ref robotik::Agent::update at each step: resizing them in the
//!   loop allocates (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include <vector>

namespace robotik
{

// ****************************************************************************
//! Flat command vector produced by an @ref Agent.
//!
//! The meaning of each value is set by the environment that reads it (its
//! action @ref Space): joint targets, wheel speeds, a gripper command... The
//! agent only fills numbers in the right order.
//!
//! @code
//! robotik::AgentAction action;
//! action.values = { 0.2f, -0.1f, 1.0f }; // e.g. dx, dy, close gripper
//! @endcode
// ****************************************************************************
struct AgentAction
{
    //! Command values, in the order of the action space.
    std::vector<float> values;
};

} // namespace robotik
