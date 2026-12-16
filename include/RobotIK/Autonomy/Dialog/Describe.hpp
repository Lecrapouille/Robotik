// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Describe.hpp
//! What the robot knows and does, in words: the text a language model reads
//! before it answers a person ("what do you see?", "what are you doing?").
//!
//! The text is made again at each request from the beliefs, the facts the
//! observers of the planner read on them, and the activity (the plan and the
//! skills). Nothing is written by hand for each belief: the words come once
//! per vocabulary item (the comment of a predicate in the domain, the words
//! of an entity in the world file).
//!
//! @par Contract
//! - Promises: reads the beliefs, never the truth; the same input gives the
//!   same text; positions are words ("0.45 m away, to the left"), not
//!   coordinates.
//! - Expects: the pointers of @ref robotik::DescribeInput are null or valid.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"

#include <cstddef>
#include <map>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class PlanExecutor;
class PlanningDomain;
class SkillScheduler;

// ****************************************************************************
//! What @ref describe reads. Only @c context is needed; each other part adds
//! its section when it is given. The pointers are not owned: they must live
//! during the call only.
//!
//! The smallest input gives the hour and the objects of the beliefs:
//! @code
//! robotik::DescribeInput const input{ .context = mission.getCellContext() };
//! robotik::describe(input);
//! // Hour: 10:00 (12.0 s since the start).
//! // Objects:
//! // - red_cube: seen 2.0 s ago, 0.45 m away, to the left
//! @endcode
//!
//! With the world and the planner, the objects get their kind and their
//! words, and the facts and the activity are added (as
//! @c MissionDialog::describe does):
//! @code
//! std::vector<std::pair<std::string, std::string>> const entities{
//!     { "red_cube", "cube" }, { "box", "bin" } };              // id, PDDL type
//! std::map<std::string, std::vector<std::string>, std::less<>> const words{
//!     { "red_cube", { "the red cube" } } };                     // world file
//! robotik::DomainSchema const domain = robotik::parseDomain(text).take();
//! robotik::ObjectsByType const objects = robotik::objectsByType(domain, entities);
//!
//! robotik::DescribeInput input{ .context = mission.getCellContext() };
//! input.entities = entities;
//! input.words = &words;
//! input.objects = &objects;              // the arguments of the facts
//! input.planning = &mission.planning();  // the observers say which facts hold
//! input.domain = &domain;                // types, and comments of the predicates
//! input.skills = &mission.skills();
//! input.planner = mission.planner();
//! robotik::describe(input);
//! // Hour: 10:00 (12.0 s since the start).
//! // Objects:
//! // - red_cube (cube, called "the red cube"): seen 2.0 s ago, 0.45 m away, to the left
//! // Facts:
//! // - (in red_cube box): resting inside the bin
//! // Activity:
//! // - running: Pick(red_cube)
//! @endcode
// ****************************************************************************
struct DescribeInput
{
    //! Beliefs, time and hour.
    CellContext const& context;
    //! Each entity id and its kind (PDDL type), as in the world file.
    std::span<std::pair<std::string, std::string> const> entities{};
    //! Words a person uses for an entity ("the red cube"), by entity id.
    std::map<std::string, std::vector<std::string>, std::less<>> const* words =
        nullptr;
    //! Objects by PDDL type: the arguments of the facts.
    ObjectsByType const* objects = nullptr;
    //! Observers of the planner: the facts.
    PlanningDomain const* planning = nullptr;
    //! The domain: the types of the arguments of each predicate, and its
    //! comment, the words of the fact in the text.
    DomainSchema const* domain = nullptr;
    //! The skills: what runs, what ended.
    SkillScheduler const* skills = nullptr;
    //! The planner: the goal and the steps.
    PlanExecutor const* planner = nullptr;
    //! Objects listed at most, the observed ones first.
    std::size_t max_objects = 12U;
    //! Facts listed at most.
    std::size_t max_facts = 40U;
    //! Ended skill runs listed at most, the last ones.
    std::size_t max_events = 5U;
};

// ----------------------------------------------------------------------------
//! What the robot knows and does now, in plain English, one fact per line.
//!
//! @code
//! robotik::DescribeInput input{ .context = mission.getCellContext(),
//!                               .skills = &mission.skills() };
//! std::string const text = robotik::describe(input);
//! @endcode
//! @param p_input What to describe.
//! @return Sections "Hour", "Objects", "People", "Facts", "Activity", each
//!   one only when it has something to say.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string describe(DescribeInput const& p_input);

} // namespace robotik
