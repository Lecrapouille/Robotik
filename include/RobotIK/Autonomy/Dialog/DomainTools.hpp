// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DomainTools.hpp
//! Tools made from the PDDL domain, without C++: each predicate a scenario
//! offers becomes a goal a person can ask for ("put the red cube in the box"
//! is @c (in red_cube box)).
//!
//! The arguments and their types come from the predicate, the description
//! from the comment written after it in the domain file. The objects the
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

#include <map>
#include <span>
#include <string>
#include <string_view>
#include <utility>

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
//! @param p_text The text of a domain file.
//! @return The comment written after each predicate of the
//!   @c :predicates section, by predicate name: "resting inside the bin".
// ----------------------------------------------------------------------------
[[nodiscard]] std::map<std::string, std::string, std::less<>>
predicateComments(std::string_view p_text);

// ----------------------------------------------------------------------------
//! Binds a goal tool for each predicate: @c achieve_in for @c in. Its
//! arguments are named after their type (@c graspable, @c bin), with a
//! number when a type comes twice.
//!
//! @param p_tools Where to bind them.
//! @param p_domain The parsed domain.
//! @param p_comments Descriptions by predicate (@ref predicateComments).
//! @param p_predicates Predicates offered to a person.
//! @return A failure naming a predicate that is unknown or derived.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
bindGoals(DialogTools& p_tools,
          DomainSchema const& p_domain,
          std::map<std::string, std::string, std::less<>> const& p_comments,
          std::span<std::string const> p_predicates);

//! Prefix of the name of a goal tool: @c achieve_in.
inline constexpr std::string_view GOAL_TOOL_PREFIX = "achieve_";

} // namespace robotik
