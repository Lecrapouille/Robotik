// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RoleCheck.hpp
//! Checks a role before the run, with every object it may take: what is wrong
//! is a message when the mission starts, not a surprise when a person asks for
//! the green cube. Private to the mission.
//!
//! @par Contract
//! - Promises: nothing moves; the trees of the recipes are built, then
//!   dropped.
//! - Errors: @c std::runtime_error that names the goal and what is wrong.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"

#include <map>
#include <string>
#include <vector>

namespace robotik
{

class MethodRunner;

//! Object of each variable of a literal, as entity ids, without the @c ?.
using Bindings = std::map<std::string, std::string, std::less<>>;

//! @return A literal with its variables replaced by their objects.
[[nodiscard]] Literal bind(Literal p_literal, Bindings const& p_bindings);

// ----------------------------------------------------------------------------
//! Checks the goals, what is served, what is kept and the recipes.
//! @param p_role The role; its goals get the types of their variables, as a
//!   goal of @ref Mission::submit does.
//! @param p_domain Offered goals.
//! @param p_runner Its planner and its knowledge; it makes the trees and the
//!   GRAFCETs of the recipes.
//! @return What the role keeps true, one literal per object.
//! @throws std::runtime_error that names what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<Literal> checkRole(RoleSpec& p_role,
                                             PlanningDomain const& p_domain,
                                             MethodRunner& p_runner);

} // namespace robotik
