// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlannerSpec.hpp
//! What a mission knows, and how its planner searches. Not what it must
//! reach: a goal comes from a role, a person or a program
//! (@ref robotik::Goal).
//!
//! Why plain data: the same description comes from a scenario file in a
//! simulation and from C++ on a real robot, where there is no YAML. Keeping
//! the reader apart (Simulation/Scenario/) lets librobotik-autonomy use the
//! planner without a file parser. The keys and their default values are in
//! doc/reference/06-pddl-planner.md.
//!
//! @par Contract
//! - Promises: plain data; nothing here reads a file.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Common/Math.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The symbols of a mission: the words it reasons with, what is true from
//! the start, and the rules. @ref Knowledge reads these files once.
//!
//! @code
//! robotik::KnowledgeSpec const room{
//!     .domain = "tidy_room.domain.pddl",
//!     .facts = { robotik::parseLiteral("(belongs red_brick brick_box)").take() },
//!     .rules = { "sorting.pl" } };
//! @endcode
// ****************************************************************************
struct KnowledgeSpec
{
    //! PDDL domain: types, predicates, actions. Empty: the mission does not
    //! reason with symbols.
    std::filesystem::path domain{};
    //! What cannot be observed and does not change: compatible(vacuum, cube).
    std::vector<Literal> facts{};
    //! Files of rules that compute predicates of the domain from the others
    //! (Prolog, @c x.pl; see InferenceEngine.hpp). Empty: none.
    std::vector<std::filesystem::path> rules{};
};

// ****************************************************************************
//! How the planner reaches a goal (@c method:).
// ****************************************************************************
enum class PlannerMethod : std::uint8_t
{
    //! @c search: a planner finds the whole plan, the executor runs it and
    //! plans again when the beliefs disagree.
    Search,
    //! With @c pabt, build a behavior tree backwards from the goal. Add
    //! possible actions below each false condition. The tree checks the
    //! estimates at every update and reacts without requesting a new plan. See
    //! Backchaining.hpp for PA-BT.
    Backchaining,
};

// ****************************************************************************
//! Settings of the PDDL planner. The default values fit a small robot: a
//! mission that plans needs none of them.
//!
//! @code
//! spec.planner.max_replans = 5U;
//! spec.planner.background = true; // a real robot never waits for a plan
//! @endcode
// ****************************************************************************
struct PlannerSpec
{
    //! Search for a plan, or grow a reactive tree from the goal.
    PlannerMethod method = PlannerMethod::Search;
    //! New plans allowed after the first one (failure, effect not seen).
    std::uint32_t max_replans = 3U;
    //! Simulated time waited before a new plan.
    Seconds replan_delay{ 0.5 };
    //! Checks the effects of each action on the beliefs once it is done.
    bool verify = true;
    //! With @ref verify — an effect counts only when the beliefs confirm it
    //! with an observation made after the step started (@c verify: observed),
    //! and the goal only when the beliefs confirm each of its literals: an
    //! unknown one is not reached. Otherwise an effect or a goal the beliefs
    //! cannot tell (unknown) is accepted.
    bool observed = false;
    //! Runs together the steps that do not depend on each other (see
    //! PlanGraph.hpp); false runs the plan step by step.
    bool parallel = true;
    //! Search preset of the planner.
    std::string search = "lama";
    //! Wall-clock safety net of one search (s).
    Seconds timeout{ 10.0 };
    //! Time of the mission between the request and the plan: the robot goes
    //! on meanwhile. The search runs in its own thread, and the plan is used
    //! exactly this long after the request, whatever the computer: a run
    //! stays reproducible. Zero: the step that asks waits for the plan.
    Seconds latency{ 0.0 };
    //! A step never waits for the search: the plan is used at the first
    //! decision after it is found (and after @ref latency). For a real
    //! robot: the time of the plan depends on the computer, so two runs may
    //! differ. False: after @ref latency, the step waits for the plan.
    bool background = false;
};

} // namespace robotik
