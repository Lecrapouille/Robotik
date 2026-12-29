// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file BeliefQueries.hpp
//! The questions a behavior tree may ask about what the robot believes:
//! "do I see this person?", "does this person come to me?", "did I greet
//! this person?". They are written in the PDDL notation of the conditions
//! (Common/Condition.hpp), so a tree says
//! `Condition: { name: "(approaching ${person})" }`.
//!
//! @par Contract
//! - Promises: every query reads the @ref Beliefs of one
//!   @ref CellContext, never the truth of a simulation. A query on a name
//!   the robot does not know answers 0 (or nothing for a measure), it does
//!   not refuse: a person may come later.
//! - Expects: the context outlives the vocabulary.
//! - Limits: @c approaching has no hysteresis: near the threshold it may
//!   change from one tick to the next; a tree that must not flicker keeps
//!   what it decided with @c (memory k).
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Common/Condition.hpp"

namespace robotik
{

// ****************************************************************************
//! The thresholds of the belief queries.
// ****************************************************************************
struct BeliefThresholds
{
    //! A person not seen for longer is not seen any more.
    Seconds max_age{ 1.0 };
    //! @c approaching: speed toward the robot (m/s) at least.
    LinearVelocity approach_speed{ 0.25 };
    //! @c approaching: distance (m) at most.
    Length approach_range{ 5.0 };
    //! @c visible: an object seen less than this ago is in view.
    Seconds visible_age{ 0.5 };
    //! @c located: with tracking, the largest doubt (standard deviation)
    //! on the position of an object the robot may walk to.
    Length located_doubt{ 0.15 };
};

// ----------------------------------------------------------------------------
//! The queries on the beliefs of one robot, for @ref compileCondition:
//!
//! | Query | Answer |
//! |-------|--------|
//! | `(seen p)` | 1 when person @c p was seen less than @c max_age ago |
//! | `(person_distance p)` | distance on the floor from the robot to @c p (m) |
//! | `(approach_speed p)` | speed of @c p toward the robot (m/s, negative when it goes away) |
//! | `(approaching p)` | 1 when @c p is seen, near and comes toward the robot |
//! | `(heard p id)` | 1 when a microphone of the robot heard the sentence @c id of @c p |
//! | `(memory k)` | the fact @c k the robot wrote (@ref Beliefs::remember), 0 when never written |
//! | `(confirmed o)` | 1 when the tracked object @c o is confirmed (@ref Beliefs::Tracking); no answer without tracking |
//! | `(visible o)` | 1 when object @c o was seen less than @c visible_age ago |
//! | `(located o)` | 1 when the robot knows where @c o is well enough to go to it: confirmed with a doubt below @c located_doubt (tracking), or seen less than @c max_age ago (no tracking) |
//!
//! The distances are from the only robot of the cell (a query on a person
//! throws @c std::logic_error when the cell has several robots). It is at
//! the origin of the beliefs, its base frame. @c heard asks every
//! microphone of the cell, on a robot or fixed to the cell.
//!
//! @code
//! robotik::ConditionVocabulary const beliefs =
//!     robotik::beliefVocabulary(context);
//! auto const near = robotik::compileCondition("(< (person_distance woman) 2)",
//!                                             beliefs).take();
//! @endcode
//! @param p_context The cell and its beliefs; kept by reference.
//! @param p_thresholds The thresholds.
//! @return The vocabulary, with the metric @c time (the clock of the robot).
// ----------------------------------------------------------------------------
[[nodiscard]] ConditionVocabulary
beliefVocabulary(CellContext const& p_context,
                 BeliefThresholds const& p_thresholds = {});

// ----------------------------------------------------------------------------
//! @return The metrics the belief conditions read: @c time only.
// ----------------------------------------------------------------------------
[[nodiscard]] Metrics beliefMetrics(CellContext const& p_context);

} // namespace robotik
