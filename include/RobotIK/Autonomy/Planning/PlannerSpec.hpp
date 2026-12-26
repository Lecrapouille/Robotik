// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlannerSpec.hpp
//! Describes what the planner must achieve and how it should search for a
//! solution.
//!
//! Plain data, filled by a program or read from the @c controller.planner:
//! block of a scenario file.
//!
//! Why plain data: the same description comes from a scenario file in a
//! simulation and from C++ on a real robot, where there is no YAML. Keeping
//! the reader apart (Simulation/Scenario/) lets librobotik-core use the
//! planner without a file parser. The keys and their default values are in
//! doc/reference/06-pddl-planner.md.
//!
//! @par Contract
//! - Promises: plain data and one free function; nothing here reads a file.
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
//! How the planner reaches the goal (@c planner.method:).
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

// ----------------------------------------------------------------------------
//! @param p_method Method to name.
//! @return "search" or "pabt", as in the YAML.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PlannerMethod p_method);

// ****************************************************************************
//! Goal and settings of the PDDL planner (@c controller.planner:, see
//! @c ControllerSpec for the YAML).
//!
//! @code
//! if (scenario.mission.controller.planner)
//!     for (robotik::Literal const& g : scenario.mission.controller.planner->goal)
//!         std::cout << "goal: " << g.toString() << '\n';
//! @endcode
// ****************************************************************************
struct PlannerSpec
{
    //! PDDL domain of the plugin: types, predicates, actions.
    std::filesystem::path domain{};
    //! What cannot be observed and does not change: compatible(vacuum, cube).
    std::vector<Literal> facts{};
    //! Files of rules that compute predicates of the domain from the others
    //! (Prolog, @c x.pl; see InferenceEngine.hpp). Empty: none.
    std::vector<std::filesystem::path> rules{};
    //! Search for a plan, or grow a reactive tree from the goal.
    PlannerMethod method = PlannerMethod::Search;
    //! Conjunction to reach.
    std::vector<Literal> goal{};
    //! Goal in PDDL, for what a list of literals cannot say (forall...).
    //! Replaces @ref goal; not checked against the beliefs.
    std::string goal_pddl{};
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
