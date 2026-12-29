// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StoryReader.hpp
//! Reads the @c story: section of a scenario file (doc/reference/07-story-file.md)
//! into a @ref robotik::StorySpec. Used by Scenario.cpp only.
//!
//! @par Contract
//! - Promises: an unknown key, action or gait is a message that names the
//!   event and the action; nothing is thrown.
//! - Expects: the node is the @c story: map, or null (no story).
//! - Errors: a @c Result. Names of actors, places and events are checked
//!   later, with the world, by @c validate. A behavior is read when an event
//!   calls it: an error in a behavior nobody calls is not seen.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Story/StorySpec.hpp"

#include <string>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! A file of shared story parts (@c x.story.yaml): places, variables and
//! behaviors, no events.
// ----------------------------------------------------------------------------
struct StoryImport
{
    //! File name, for the messages.
    std::string file;
    //! The whole file (its @c story: map).
    ConfigNode node;
};

// ----------------------------------------------------------------------------
//! Reads a story; the @c call actions are expanded here, so the
//! @ref robotik::StorySpec has no behavior left.
//! @param p_node The @c story: map of a scenario, or a null node.
//! @param p_imports The files of @c story.imports, already loaded, in order.
//! @return The story; empty for a null node without imports.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<StorySpec> readStory(ConfigNode const& p_node,
                                          std::vector<StoryImport> const& p_imports);

} // namespace robotik
