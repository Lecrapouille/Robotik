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
//!   goals: [ (ready) ]              # reached first, without being asked
//!   serve: [ (on ?cup ?place) ]     # what a person may ask
//!   rest: [ (at station) ]          # when there is nothing else to do
//!   recipes:                        # known ways, before the planner
//!     - { achieves: (on ?cup table1), behavior_tree: scenarios/x.bt.yaml }
//!   patience: 30                    # s, for the answer to a question
//!   planning: { domain: scenarios/cafe.domain.pddl, verify: observed }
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
#include "RobotIK/Simulation/Assets/Config.hpp"

#include <filesystem>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Reads the settings of the planner: domain file, goal, replans.
//! @param p_root Root of the package.
//! @param p_node @c controller.planner: or @c mission.planning:.
//! @return The settings, or what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<PlannerSpec>
readPlanner(std::filesystem::path const& p_root, ConfigNode const& p_node);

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
