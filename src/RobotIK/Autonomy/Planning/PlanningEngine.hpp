// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanningEngine.hpp
//! Gives RobotIK a small interface to a planning library. The default library
//! is Kairos. Private to the core: a plugin chooses the planner in the
//! scenario file, and reads the answers in PlanTypes.hpp.
//!
//! The planner reads what can be done (the domain) and what is wanted (the
//! goal), and returns a list of actions (see doc/reference/glossary.md:
//! "PDDL"). Only src/RobotIK/Autonomy/Planning/Kairos/ knows Kairos.
//!
//! @par Contract
//! - Promises: the same problem and options give the same plan.
//! - Promises: @c submit never waits for a search that has its own thread
//!   (Kairos, except in the web page, which has no threads).
//! - Expects: a PDDL problem as text; one search at a time.
//! - Promises: @c cancel never waits: the answer of a cancelled search is
//!   dropped when it comes.
//! - Not real time: @c solve and @c take wait for the search.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/PlanTypes.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Solves a problem written in PDDL.
//!
//! Load the domain once, then call @ref solve for each new state of the
//! world (each replan).
//!
//! @code
//! auto planner = robotik::makeKairosPlanner();
//! std::string const errors = planner->load(domain_text, "pick.domain.pddl");
//! if (!errors.empty())
//!     throw std::runtime_error(errors);
//! robotik::PlanningResult const plan = planner->solve(problem_text, {});
//! @endcode
// ****************************************************************************
class PlanningEngine
{
public:

    virtual ~PlanningEngine() = default;

    // -------------------------------------------------------------------------
    //! Checks a domain. The domain is kept for the next @ref solve calls.
    //! @param p_domain PDDL text of the domain.
    //! @param p_file File of the domain, only named in the error locations.
    //! @return Empty when valid, the diagnostics otherwise.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::string
    load(std::string const& p_domain, std::filesystem::path const& p_file) = 0;

    // -------------------------------------------------------------------------
    //! Plans against the loaded domain.
    //! @param p_problem PDDL text of the problem (objects, initial state,
    //!   goal).
    //! @param p_options Search preset, seed and timeout.
    //! @return The plan, or why there is none.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual PlanningResult
    solve(std::string const& p_problem, PlanningOptions const& p_options) = 0;

    // -------------------------------------------------------------------------
    //! Tells whether a plan still works for another state of the world: each
    //! action may start when its turn comes, and the goal holds at the end.
    //! Much faster than a search. A change that does not touch the plan (a
    //! door it never uses) leaves it valid.
    //! @param p_problem PDDL text of the problem, with the state of now.
    //! @param p_steps Steps of a plan of this domain, as @ref solve gave them.
    //! @return True when the plan reaches the goal from this state; false also
    //!   for an engine that cannot tell.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool
    isValid(std::string const& /*p_problem*/,
            std::vector<GroundAction> const& /*p_steps*/) const
    {
        return false;
    }

    // -------------------------------------------------------------------------
    //! Starts a search and returns at once, for an engine that has a thread.
    //! The search in progress, if any, is cancelled. An engine without a
    //! thread solves here: the caller sees the same answers, later calls
    //! return at once.
    //!
    //! @code
    //! planner->submit(problem_text, {});
    //! while (!planner->isReady())
    //!     step();                       // the robot goes on
    //! robotik::PlanningResult const plan = planner->take();
    //! @endcode
    //! @param p_problem PDDL text of the problem.
    //! @param p_options Search preset, seed and timeout.
    // -------------------------------------------------------------------------
    virtual void submit(std::string p_problem, PlanningOptions p_options)
    {
        m_answer = solve(p_problem, p_options);
    }

    // -------------------------------------------------------------------------
    //! @return True when @ref take answers without waiting.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool isReady() const
    {
        return m_answer.has_value();
    }

    // -------------------------------------------------------------------------
    //! The answer of the last @ref submit, given once. Waits for the search
    //! when it is not over.
    //! @return The plan, or why there is none.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual PlanningResult take()
    {
        PlanningResult answer;
        if (m_answer)
        {
            answer = std::move(*m_answer);
            m_answer.reset();
        }
        return answer;
    }

    // -------------------------------------------------------------------------
    //! Drops the last @ref submit: the search stops and its answer is lost.
    //! No effect without a search.
    // -------------------------------------------------------------------------
    virtual void cancel()
    {
        m_answer.reset();
    }

private:

    //! Answer of an engine without a thread.
    std::optional<PlanningResult> m_answer;
};

// ----------------------------------------------------------------------------
//! Creates the default engine.
//! @return A Kairos planner with no domain loaded.
// ----------------------------------------------------------------------------
[[nodiscard]] std::unique_ptr<PlanningEngine> makeKairosPlanner();

} // namespace robotik
