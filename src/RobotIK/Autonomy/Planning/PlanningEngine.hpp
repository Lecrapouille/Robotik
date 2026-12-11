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
//! - Expects: a PDDL problem as text.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/PlanTypes.hpp"

#include <filesystem>
#include <memory>
#include <string>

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
};

// ----------------------------------------------------------------------------
//! Creates the default engine.
//! @return A Kairos planner with no domain loaded.
// ----------------------------------------------------------------------------
[[nodiscard]] std::unique_ptr<PlanningEngine> makeKairosPlanner();

} // namespace robotik
