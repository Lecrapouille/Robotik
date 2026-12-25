// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DomainTools.hpp
//! Tools made from the PDDL domain: each predicate the scenario logic
//! offers (@ref robotik::PlanningDomain::offer) becomes a goal a person can
//! ask for ("put the red cube in the box" is @c (in red_cube box)).
//!
//! The arguments and their types come from the predicate, the description
//! from the comment written after it in the domain file (read by
//! @ref robotik::parseDomain). The objects the
//! robot may name come from the entities of the world and the types of the
//! domain (a cube is also a graspable and an object).
//!
//! @par Contract
//! - Promises: a generated tool has the arguments of its predicate, nothing
//!   else; an argument the person does not know stays open (exists).
//! - Errors: a predicate unknown to the domain, or a derived one, is a
//!   failed @c Result.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"

#include <map>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Lists the objects by PDDL type, each one under its type and the types
//! above it.
//!
//! @code
//! robotik::ObjectsByType const objects = robotik::objectsByType(
//!     domain, { { "red_cube", "cube" }, { "box", "bin" } });
//! // objects["graspable"] == { "red_cube" }
//! @endcode
//! @param p_domain The domain: its types and their parents.
//! @param p_entities Each entity id and its kind, as in the world file;
//!   an entity without a kind is left out.
//! @return The ids by type, in the order given.
// ----------------------------------------------------------------------------
[[nodiscard]] ObjectsByType
objectsByType(DomainSchema const& p_domain,
              std::span<std::pair<std::string, std::string> const> p_entities);

// ----------------------------------------------------------------------------
//! Binds a goal tool for each predicate: @c achieve_in for @c in. Its
//! arguments are named after their type (@c graspable, @c bin), with a
//! number when a type comes twice.
//!
//! @code
//! robotik::DomainSchema const domain = robotik::parseDomain(text).take();
//! robotik::require(robotik::bindGoals(tools, domain, std::vector<std::string>{ "in" }));
//! // tools has achieve_in(graspable, bin): "Make (in ...) true: resting inside the bin."
//! @endcode
//! @param p_tools Where to bind them.
//! @param p_domain The parsed domain; the comment of each predicate
//!   (@ref PredicateSchema::comment) describes its goal.
//! @param p_predicates Predicates offered to a person.
//! @return A failure naming a predicate that is unknown or derived.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
bindGoals(DialogTools& p_tools,
          DomainSchema const& p_domain,
          std::span<std::string const> p_predicates);

// ----------------------------------------------------------------------------
//! Binds a tool for each fact a person may tell: @c tell_expected for
//! @c expected. Same names of arguments as @ref bindGoals; all are required.
//! @param p_tools Where to bind them.
//! @param p_domain The parsed domain.
//! @param p_rules What a person may tell (@ref PlanningDomain::ask).
//! @return A failure naming a predicate that is unknown, derived or without
//!   argument.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> bindFacts(DialogTools& p_tools,
                                     DomainSchema const& p_domain,
                                     std::span<AskRule const> p_rules);

// ----------------------------------------------------------------------------
//! The arguments of a predicate as arguments of a tool, named after their
//! type (@c cup, @c place), with a number when a type comes twice.
//! @param p_predicate A predicate of the domain.
//! @return One entry per argument, in order.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<ParamSpec>
paramsOf(PredicateSchema const& p_predicate);

//! Prefix of the name of a tool that tells a fact: @c tell_expected.
inline constexpr std::string_view FACT_TOOL_PREFIX = "tell_";

//! Prefix of the name of a goal tool: @c achieve_in.
inline constexpr std::string_view GOAL_TOOL_PREFIX = "achieve_";

} // namespace robotik
