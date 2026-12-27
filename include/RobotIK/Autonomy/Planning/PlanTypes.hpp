// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanTypes.hpp
//! The data the planner gives back, to show it and to test it: the answer of
//! a search (@ref robotik::PlanningResult), the order of the steps of a plan
//! (@ref robotik::StepOrder) and the tree of PA-BT
//! (@ref robotik::BackchainTree). @ref robotik::PlanExecutor fills them; the
//! algorithms that compute them are private to the core.
//!
//! Why public: the Planner panel, the run report and the tests read what the
//! planner did, but the planner itself (Kairos, the ordering of the steps,
//! PA-BT) is private to the core. These types carry the results across that
//! border, with no Kairos type in them.
//!
//! @par Contract
//! - Promises: plain data, no algorithm; names are PDDL names.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! How the planner searches. A run is reproducible: one thread, a fixed
//! search and no anytime improvement (they depend on the wall clock).
//!
//! @code
//! robotik::PlanningOptions options;
//! options.search = "ff";
//! options.timeout = std::chrono::seconds(2);
//! @endcode
// ****************************************************************************
struct PlanningOptions
{
    //! Search preset of the planner (Kairos: ff, lama, eager-lama...).
    std::string search = "lama";
    //! Seed of the search, for the planners that draw at random.
    std::uint64_t seed = 0U;
    //! Safety net only: a plan found before it does not depend on it.
    std::chrono::milliseconds timeout{ std::chrono::seconds(10) };
};

// ****************************************************************************
//! Answer of the planner.
//!
//! @code
//! robotik::PlanningResult const result = planner->solve(problem, options);
//! if (result.solved())
//!     for (auto const& step : result.steps)
//!         std::cout << step.name << '\n';
//! else
//!     std::cerr << robotik::toString(result.status) << '\n' <<
//!     result.diagnostics;
//! @endcode
// ****************************************************************************
struct PlanningResult
{
    // ------------------------------------------------------------------------
    //! How the search ended.
    // ------------------------------------------------------------------------
    enum class Status : std::uint8_t
    {
        Solved,      //!< @ref steps reach the goal (empty: it already holds).
        Unsolvable,  //!< Proved: no plan exists from this state.
        NoPlanFound, //!< Every state searched without a plan: none exists as
                     //!< far as the planner can tell, without a proof.
        GaveUp,      //!< Stopped before the end (memory, problem too large,
                     //!< cancelled): a plan may exist.
        TimedOut,    //!< The wall clock timeout ended the search: the answer
                     //!< depends on the machine (see PlanningOptions::timeout).
        Invalid,     //!< Domain or problem rejected: see @ref diagnostics.
    };

    //! How the search ended.
    Status status = Status::Invalid;
    //! The plan, in order, when @ref status is @c Solved.
    std::vector<GroundAction> steps;
    //! Errors and warnings of the planner, one per line, with locations.
    std::string diagnostics;
    //! Raw answer of the planner (status, plan text, statistics).
    std::string report;
    //! Number of states the search expanded.
    std::size_t expanded = 0U;
    //! Time spent planning (wall clock).
    Seconds elapsed{ 0.0 };
};

// ------------------------------------------------------------------------
//! @return True when a plan was found.
// ------------------------------------------------------------------------
[[nodiscard]] inline bool solved(PlanningResult const& p_result)
{
    return p_result.status == PlanningResult::Status::Solved;
}

// ----------------------------------------------------------------------------
//! Names a planning status, for logs.
//! @param p_status Status to name.
//! @return For example "solved" or "unsolvable".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PlanningResult::Status p_status);

// ****************************************************************************
//! The start or the end of a step.
//!
//! @code
//! robotik::PlanEvent const end_of_first{ 0u, true };
//! @endcode
// ****************************************************************************
struct PlanEvent
{
    //! Index of the step in the plan.
    std::size_t step = 0U;
    //! True for the end of the step, false for its start.
    bool end = false;

    //! Same step, same end.
    bool operator==(PlanEvent const&) const = default;
};

// ****************************************************************************
//! Events a step waits for: before it starts, before it ends (its own start
//! is implied).
//!
//! @code
//! for (robotik::PlanEvent const& e : order[2].start_after)
//!     std::cout << "step 2 starts after " << (e.end ? "end" : "start")
//!               << " of step " << e.step << '\n';
//! @endcode
// ****************************************************************************
struct StepOrder
{
    //! Events that must happen before the step starts.
    std::vector<PlanEvent> start_after;
    //! Events that must happen before the step ends.
    std::vector<PlanEvent> end_after;
};

//! No action: a condition of the goal has no parent action.
inline constexpr std::size_t NO_ACTION =
    std::numeric_limits<std::size_t>::max();

// ****************************************************************************
//! A condition of the tree: a ground literal, read on the beliefs at each
//! tick.
// ****************************************************************************
struct BackchainCondition
{
    //! Ground literal (PDDL names).
    Literal literal;
    //! Action this condition is a precondition of; @ref NO_ACTION for a
    //! condition of the goal.
    std::size_t action = NO_ACTION;
    //! The actions that make it true were looked for (maybe none).
    bool expanded = false;
    //! Actions that make it true, in the order they are tried.
    std::vector<std::size_t> achievers;
};

// ****************************************************************************
//! An action of the tree: a ground action of the domain and its
//! preconditions.
// ****************************************************************************
struct BackchainAction
{
    //! Ground action (PDDL names).
    GroundAction action;
    //! Condition this action makes true.
    std::size_t condition = 0U;
    //! Its preconditions, as conditions of the tree.
    std::vector<std::size_t> preconditions;
};

// ****************************************************************************
//! The whole tree, in two flat lists: conditions and actions point at each
//! other by index.
//!
//! @code
//! robotik::BackchainTree tree = robotik::backchainTree(goal.literals);
//! for (robotik::GroundAction const& a : robotik::achievers(schema, objects, goal))
//!     robotik::attach(tree, 0U, a, robotik::groundPreconditions(schema, a));
//! @endcode
// ****************************************************************************
struct BackchainTree
{
    //! Every condition; the first ones are the goal.
    std::vector<BackchainCondition> conditions;
    //! Every action.
    std::vector<BackchainAction> actions;
    //! Conditions of the goal, in order.
    std::vector<std::size_t> goal;
};

} // namespace robotik
