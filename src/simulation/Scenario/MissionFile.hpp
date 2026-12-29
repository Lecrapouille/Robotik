// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MissionFile.hpp
//! Reads what the robots are for: the @c mission: section of a scenario or
//! an @c x.mission.yaml file, and the settings of the planner.
//!
//! @code{.yaml}
//! # scenarios/cafe.mission.yaml, named by  mission: scenarios/cafe.mission.yaml
//! mission:
//!   role: You are a waiter in a small cafe. Be polite and brief.
//!   domain: scenarios/cafe.domain.pddl   # the words, and what changes them
//!   rules: scenarios/cafe.pl        # what follows from them (Prolog)
//!   facts: [ (belongs tea shelf) ]  # true from the start
//!   goals: [ (ready) ]              # reached first, without being asked
//!   serve: [ (on ?cup ?place) ]     # what a person may ask
//!   rest: [ (at station) ]          # when there is nothing else to do
//!   recipes:                        # known ways, before the planner
//!     - { achieves: (on ?cup table1), behavior_tree: scenarios/x.bt.yaml }
//!   patience: 30                    # s, for the answer to a question
//!   planning: { verify: observed }  # settings of the planner
//! @endcode
//!
//! The file gives data (@ref robotik::RoleSpec): the mission does not know
//! YAML, and a robot program fills the same data in C++.
//!
//! @par Contract
//! - Promises: a wrong key or value is a @c Result failure that names it.
//!   The goals are checked against the domain when the mission starts.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Faults/Faults.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Reads one fault of a scenario or of a case of an experiment: at a time
//! (@c { resource, at, action }) or at random (@c { resource, rate }).
//! @param p_node The fault.
//! @param p_where Name of its list, for the messages.
//! @param p_faults Takes a fault at a time.
//! @param p_random Takes a fault at random.
//! @return What is wrong, if any.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> readFault(ConfigNode const& p_node,
                                     std::string const& p_where,
                                     std::vector<Fault>& p_faults,
                                     std::vector<RandomFault>& p_random);

// ----------------------------------------------------------------------------
//! Reads the symbols of a mission: @c domain, @c facts, @c rules.
//! @param p_root Root of the package.
//! @param p_node Where the keys are; its other keys are not looked at.
//! @param p_section Name of @p p_node, for the messages.
//! @return Them, or what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<KnowledgeSpec>
readKnowledge(std::filesystem::path const& p_root,
              ConfigNode const& p_node,
              std::string const& p_section);

// ----------------------------------------------------------------------------
//! Reads @c controller.planner:, the short form of a mission with one goal:
//! the domain, the settings of the planner and the goal.
//! @param p_spec Where to write; its dialog is read already.
//! @param p_root Root of the package.
//! @param p_node The section.
//! @return What is wrong, if any.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> readPlanner(MissionSpec& p_spec,
                                       std::filesystem::path const& p_root,
                                       ConfigNode const& p_node);

// ----------------------------------------------------------------------------
//! Reads a GRAFCET: its file, end conditions, operator inputs and events.
//! @param p_root Root of the package.
//! @param p_node @c controller.grafcet:, or @c grafcet: of a recipe.
//! @return The GRAFCET, or what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<GrafcetSpec>
readGrafcet(std::filesystem::path const& p_root, ConfigNode const& p_node);

// ----------------------------------------------------------------------------
//! Reads a mission into @p_spec: its role, its planner, and what the role
//! changes in the dialog (the system text; requests wait; the robot tells
//! how a goal ends).
//! @param p_spec Where to write; its dialog is read already.
//! @param p_root Root of the package.
//! @param p_node The section, or the path of an @c x.mission.yaml file.
//! @param p_dialog The @c dialog: section, whose own keys win.
//! @return What is wrong, if any.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> readMission(MissionSpec& p_spec,
                                       std::filesystem::path const& p_root,
                                       ConfigNode const& p_node,
                                       ConfigNode const& p_dialog);

} // namespace robotik
