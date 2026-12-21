// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StoryQueries.hpp
//! Defines the questions that a condition can ask about a story, such as
//! whether an event finished or someone spoke.
//! @c (said visitor hello), @c (story_var registered), @c (at visitor desk)...
//!
//! The @ref SimulatedMission adds them to its vocabulary; another program that plays a
//! story on its own @ref StoryWorld adds them to the vocabulary it compiles
//! the story with (doc/reference/07-story-file.md, "Queries of the story").
//!
//! @par Contract
//! - Promises: an event, a variable or an actor that the story does not
//!   have is refused when the condition is compiled; before the story
//!   exists, an event query reads 0 and a variable its first value.
//! - Expects: the description of the story and of the world outlive the
//!   queries (kept by reference).
//! - Errors: the queries throw @c std::invalid_argument for a wrong
//!   argument, which the compiler turns into a load error.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Math.hpp"

#include <functional>
#include <string_view>
#include <vector>

namespace robotik
{

class Story;
struct StorySpec;
struct CellDesc;

// ----------------------------------------------------------------------------
//! The queries of a story.
//! @param p_spec The story; kept by reference.
//! @param p_desc The world, for its actors; kept by reference.
//! @param p_story The story being played, or null before it is built.
//! @param p_pose Where an entity is now (an id, or @c id.frame); throws
//!   @c std::invalid_argument when the world has no such entity.
//! @return The queries, to add to a @ref ConditionVocabulary.
//!
//! @code
//! robotik::ConditionVocabulary vocabulary{ { "time" }, {} };
//! vocabulary.queries = robotik::storyQueries(
//!     spec, desc, [&] { return story.get(); },
//!     [&](std::string_view p_id) { return world.requirePose(p_id); });
//! @endcode
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<ConditionQuery>
storyQueries(StorySpec const& p_spec,
             CellDesc const& p_desc,
             std::function<Story const*()> p_story,
             std::function<Pose(std::string_view)> p_pose);

} // namespace robotik
