// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TreeFile.hpp
//! Builds a behavior tree from its file, and checks before the run that every
//! skill and every condition it names exists.
//!
//! The names in a tree may hold keys: @c Detect(${object}) runs the skill
//! @c Detect(red_cube) when @c object is @c red_cube. One tree then serves
//! every object:
//!
//! @code{.yaml}
//! Blackboard: { object: red_cube }        # default, as for a C++ argument
//! BehaviorTree:
//!   Sequence:
//!     children:
//!       - Action: { name: "Detect(${object})" }
//!       - Action: { name: "Approach(${object})" }
//! @endcode
//!
//! @par Contract
//! - Promises: a mistake in the file is a failure that names the file. An
//!   action with a key must fit one skill at least; when the value of its
//!   keys is known at the load, that skill must exist.
//! - Expects: every skill is in the scheduler already.
//! - Not real time: it reads a file and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/TreeTypes.hpp"

#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <span>
#include <string>

namespace robotik
{

class SkillScheduler;

//! Values given to the keys of a tree, by name.
using TreeArguments = std::map<std::string, std::string, std::less<>>;

// ****************************************************************************
//! What a tree may name.
// ****************************************************************************
struct TreeNames
{
    //! Receives the nodes; it holds those of the plugin.
    bt::NodeFactory& factory;
    //! The skills of the actions.
    SkillScheduler& skills;
    //! What the conditions written as text may read: the beliefs.
    ConditionVocabulary vocabulary;
    //! The metrics these conditions read at each tick.
    std::function<Metrics()> metrics;
};

// ----------------------------------------------------------------------------
//! Reads a @c x.bt.yaml file.
//! @param p_file The file.
//! @param p_names What it may name.
//! @param p_arguments Values of its keys; they replace the ones of its
//!   @c Blackboard section.
//! @param p_strict Refuses an argument that the file names nowhere: neither
//!   @c ${key} nor in its @c Blackboard section.
//! @return The tree, ready to tick, or what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::unique_ptr<bt::Tree>>
loadTreeFile(std::filesystem::path const& p_file,
             TreeNames const& p_names,
             TreeArguments const& p_arguments,
             bool p_strict);

// ----------------------------------------------------------------------------
//! Checks a tree for several objects without making it for each one: the file
//! is read once, and no skill is kept.
//! @param p_file The file.
//! @param p_names What it may name.
//! @param p_arguments Values of its keys, once per object.
//! @return Nothing, or what is wrong for one of them.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void>
checkTreeFile(std::filesystem::path const& p_file,
              TreeNames const& p_names,
              std::span<TreeArguments const> p_arguments);

} // namespace robotik
