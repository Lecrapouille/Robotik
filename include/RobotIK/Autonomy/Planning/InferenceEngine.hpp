// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file InferenceEngine.hpp
//! What reads a file of rules (@c x.pl) and says what follows from the facts
//! the robot believes: "a toy goes where the toys of its kind go".
//!
//! The core knows no rule language. A program adds one at its start, as it
//! adds the language models: @c robotik::addPrologRules() of
//! librobotik-prolog adds Prolog.
//!
//! @par Contract
//! - Promises: the engine decides nothing. It gets facts and gives facts;
//!   the beliefs of the robot stay the only source of what changes.
//! - Expects: engines are added before the first mission opens.
//! - Errors: a file that does not load is a @c Result with the line; a rule
//!   too long to compute gives an error at @c solve, and the predicate is
//!   unknown.
//! - Not real time: called at the decisions of the mission, never at each
//!   control period.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Common/Result.hpp"

#include <compare>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

//! An atom and its value in the beliefs.
using ObservedAtom = std::pair<Atom, Truth>;

// ****************************************************************************
//! A predicate and its number of arguments: @c belongs/2.
//!
//! @code
//! robotik::PredicateName const belongs{ "belongs", 2U };
//! @endcode
// ****************************************************************************
struct PredicateName
{
    std::string name{};     //!< In lower case.
    std::size_t arity = 0U; //!< Number of arguments.

    //! Compares the name, then the number of arguments.
    auto operator<=>(PredicateName const&) const = default;
};

// ****************************************************************************
//! Computes predicates from rules (see the file comment).
//!
//! Three values matter: a rule that reads something unknown must answer
//! unknown, not false, when the answer depends on it. An engine that treats
//! what it does not know as false cannot be used here.
//!
//! @code
//! auto engine = robotik::openRules({ "sorting.pl" }, { { "belongs", 2U } });
//! engine.value()->setFacts(facts);
//! auto const answers = engine.value()->solve({ "belongs", 2U });
//! @endcode
// ****************************************************************************
class InferenceEngine
{
public:

    virtual ~InferenceEngine() = default;

    // -------------------------------------------------------------------------
    //! Reads the rules, once.
    //! @param p_files The files.
    //! @param p_given Predicates the robot gives as facts: what a rule may
    //!   read, besides the predicates the rules define.
    //! @return Why a rule cannot be used: its syntax, a predicate nobody
    //!   gives (a typo would be false for ever).
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<void>
    load(std::vector<std::filesystem::path> const& p_files,
         std::vector<PredicateName> const& p_given) = 0;

    //! @return The predicates the rules define, sorted.
    [[nodiscard]] virtual std::vector<PredicateName> getDefined() const = 0;

    // -------------------------------------------------------------------------
    //! Replaces every fact: what the robot believes now. A false atom is
    //! left out.
    //! @param p_facts The true atoms, and the unknown ones.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<void>
    setFacts(std::span<ObservedAtom const> p_facts) = 0;

    // -------------------------------------------------------------------------
    //! Computes a predicate for all the objects at once.
    //! @param p_predicate A predicate of @ref getDefined.
    //! @return The atoms that are true or unknown; the others are false.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<std::vector<ObservedAtom>>
    solve(PredicateName const& p_predicate) = 0;
};

//! Makes an empty engine.
using InferenceEngineMaker = std::function<std::unique_ptr<InferenceEngine>()>;

// ----------------------------------------------------------------------------
//! Offers a rule language to every mission of the program.
//! @code
//! robotik::addPrologRules(); // librobotik-prolog: the files .pl
//! @endcode
//! @param p_extension Extension of its files, with the point: @c ".pl".
//! @param p_maker Makes an engine.
//! @throw std::logic_error for an extension added twice, or an empty maker.
// ----------------------------------------------------------------------------
void addInferenceEngine(std::string p_extension, InferenceEngineMaker p_maker);

//! @return True when the program reads the rules of this extension.
[[nodiscard]] bool hasInferenceEngine(std::string const& p_extension);

// ----------------------------------------------------------------------------
//! Reads files of rules with the engine of their extension.
//! @param p_files The files, all of the same extension.
//! @param p_given See @ref InferenceEngine::load.
//! @return The engine, or why there is none: this program has no engine for
//!   the extension, or a rule is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::unique_ptr<InferenceEngine>>
openRules(std::vector<std::filesystem::path> const& p_files,
          std::vector<PredicateName> const& p_given);

} // namespace robotik
