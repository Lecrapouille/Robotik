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
//! @par Contract
//! - Promises: plain data; the environment gives the numbers their meaning.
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
