// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Knowledge.hpp
//! Says whether a fact is true for the robot now: @c (tidy red_brick). The
//! planner, the recipes, what a role keeps true and the dialog all ask here,
//! so they never disagree.
//!
//! A predicate gets its value from the first of these that knows it:
//! -# an observer of the logic (@ref robotik::PlanningDomain::observe);
//! -# a C++ rule of the logic (@ref robotik::PlanningDomain::derive);
//! -# a file of rules (@c planner.rules, @ref robotik::InferenceEngine);
//! -# a @c :derived rule of the PDDL domain;
//! -# what persons told, and the facts of the scenario.
//!
//! @par Contract
//! - Promises: reads the beliefs, changes nothing. Three values: unknown is
//!   never taken for false, also through a rule.
//! - Expects: atoms with the PDDL names of the objects (lower case).
//! - Errors: a literal that does not fit the domain is a @c Result of
//!   @ref robotik::Knowledge::check.
//! - Not real time: called at the decisions of the mission; it allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/InferenceEngine.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"

#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class Beliefs;
struct CellContext;

// ****************************************************************************
//! An object of the problem: a @ref PlanningEntity with a @c kind.
//!
//! @code
//! for (robotik::PlanningObject const& o : executor.objects())
//!     std::cout << o.name << " - " << o.type << "   ; entity " << o.id <<
//!     '\n';
//! @endcode
// ****************************************************************************
struct PlanningObject
{
    //! Entity id, as in the world file.
    std::string id;
    //! Lower-case name in the PDDL problem.
    std::string name;
    //! PDDL type (the @c kind of the entity).
    std::string type;
};

// ****************************************************************************
//! An engine with its rules, and the last answers: the rules are computed
//! again only when a fact changed. Shared by the goals of a mission.
//!
//! @code
//! auto book = std::make_shared<robotik::RuleBook>(engine.take());
//! book->give(facts);
//! robotik::Truth const goes =
//!     book->ask({ "belongs", { "giraffe", "animal_box" } });
//! @endcode
// ****************************************************************************
class RuleBook
{
public:

    //! @param p_engine The engine, its rules read (@ref openRules).
    explicit RuleBook(std::unique_ptr<InferenceEngine> p_engine);

    // -------------------------------------------------------------------------
    //! Gives what the robot believes now; the same facts again cost one
    //! comparison.
    //! @param p_facts The facts, in a stable order.
    // -------------------------------------------------------------------------
    void give(std::vector<ObservedAtom> p_facts);

    // -------------------------------------------------------------------------
    //! @param p_atom The atom to compute, of a predicate the rules define.
    //! @return Its value for the facts of @ref give; unknown when the engine
    //!   fails (@ref getError).
    // -------------------------------------------------------------------------
    [[nodiscard]] Truth ask(Atom const& p_atom);

    //! @return True when the rules define this predicate.
    [[nodiscard]] bool defines(std::string_view p_predicate) const;

    //! @return The predicates the rules define.
    [[nodiscard]] std::vector<PredicateName> const& getDefined() const
    {
        return m_defined;
    }

    //! @return The last failure of the engine, or empty.
    [[nodiscard]] std::string const& getError() const
    {
        return m_error;
    }

private:

    std::unique_ptr<InferenceEngine> m_engine;        //!< Computes.
    std::vector<PredicateName> m_defined;             //!< Of the rules.
    std::optional<std::vector<ObservedAtom>> m_facts; //!< Given last.
    //! Answers for @ref m_facts, by predicate.
    std::map<std::string, std::map<Atom, Truth>, std::less<>> m_answers;
    std::string m_error; //!< See @ref getError.
};

// ****************************************************************************
//! What the robot believes, as facts of the PDDL domain (see the file
//! comment). Owned by a @ref PlanExecutor; a mission gives the one in use
//! (@c Mission::getKnowledge).
//!
//! @code
//! robotik::Knowledge const& knowledge = *mission.getKnowledge();
//! auto const goal = robotik::parseLiteral("(tidy red_brick)").take();
//! knowledge.evaluate(goal, context);     // True, False or Unknown
//! // Which toys are in the box? One atom per answer.
//! auto const pattern = robotik::parsePattern("(inside ?toy box)").take();
//! for (robotik::ObservedAtom const& found : knowledge.query(pattern, context))
//!     std::cout << robotik::toString(found.first) << '\n';
//! @endcode
// ****************************************************************************
class Knowledge
{
public:

    // -------------------------------------------------------------------------
    //! @param p_domain Observers and C++ rules; it outlives this object.
    //! @param p_schema Predicates and types.
    //! @param p_objects Objects of the world.
    //! @param p_facts Facts of the scenario.
    //! @param p_rules Rules of a file, or null.
    // -------------------------------------------------------------------------
    Knowledge(PlanningDomain const& p_domain,
              DomainSchema p_schema,
              std::vector<PlanningObject> p_objects,
              std::vector<Literal> p_facts,
              std::shared_ptr<RuleBook> p_rules = {});

    // -------------------------------------------------------------------------
    //! @param p_atom Its arguments in lower case (PDDL names).
    //! @param p_context Beliefs and time.
    //! @return What the robot believes of it now; unknown for a belief too
    //!   old, or a predicate the domain does not have.
    // -------------------------------------------------------------------------
    [[nodiscard]] Truth evaluate(Atom const& p_atom,
                                 CellContext const& p_context) const;

    //! Same for a literal: the negation of unknown is unknown.
    [[nodiscard]] Truth evaluate(Literal const& p_literal,
                                 CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Several literals at once, from the same beliefs: what they share (an
    //! atom, the facts, the search of a file of rules) is computed once. Use
    //! it for a list of goals read at each decision.
    //! @param p_literals Their arguments in lower case.
    //! @param p_context Beliefs and time.
    //! @return Their values, in the same order.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Truth>
    evaluate(std::span<Literal const> p_literals,
             CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Finds every object that fits.
    //! @param p_pattern A literal whose arguments may be variables,
    //!   @c (inside ?toy box).
    //! @param p_context Beliefs and time.
    //! @return The atoms that make the literal true or unknown, with that
    //!   value; the others are false. Empty for a pattern @ref check refuses.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ObservedAtom>
    query(Literal const& p_pattern, CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! @param p_context Beliefs and time.
    //! @return Every atom the robot computes by itself, with its value:
    //!   observed, or given by a C++ rule or a file of rules. Not those of the
    //!   PDDL rules, which the planner computes too.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ObservedAtom>
    observe(CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! @param p_beliefs What persons told.
    //! @return What no sensor gives and the robot takes as true: told by
    //!   persons, else the facts of the scenario.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Atom> getFacts(Beliefs const& p_beliefs) const;

    // -------------------------------------------------------------------------
    //! Checks a literal against the domain and the world: the predicate, the
    //! number of arguments, the type of each object.
    //! @param p_literal The literal; a variable fits any type.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> check(Literal const& p_literal) const;

    // -------------------------------------------------------------------------
    //! @return True when the robot finds the value of this predicate by
    //!   itself: not only from words and facts, which nothing makes false.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool canTell(std::string_view p_predicate) const;

    // -------------------------------------------------------------------------
    //! @return True when C++ or a file of rules computes the predicate: the
    //!   planner gets its value of now and does not know that an action
    //!   changes it. False for a @c :derived rule.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isOpaque(std::string_view p_predicate) const;

    // -------------------------------------------------------------------------
    //! @param p_names PDDL object names.
    //! @return The entity ids; an unknown name is kept.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string>
    ids(std::vector<std::string> const& p_names) const;

    //! @return Names of the objects and constants of a type.
    [[nodiscard]] std::vector<std::string> const&
    getNames(std::string_view p_type) const;

    //! Sets the age after which a belief is unknown (infinite by default).
    void setMaxAge(Seconds p_age)
    {
        m_max_age = p_age;
    }

    //! @return Predicates, types and actions of the domain.
    [[nodiscard]] DomainSchema const& getSchema() const
    {
        return m_schema;
    }

    //! @return Objects of the world.
    [[nodiscard]] std::vector<PlanningObject> const& getObjects() const
    {
        return m_objects;
    }

    //! @return The last failure of the rules, or empty.
    [[nodiscard]] std::string getRuleError() const
    {
        return m_rules ? m_rules->getError() : std::string{};
    }

private:

    //! Questions asked together, with what was computed for them.
    struct Evaluation;
    //! Object of each variable of a formula, with its @c ?.
    using Bindings = std::map<std::string, std::string, std::less<>>;

    [[nodiscard]] Truth evaluate(Atom const& p_atom,
                                 Evaluation& p_evaluation) const;
    [[nodiscard]] Truth evaluate(Formula const& p_formula,
                                 Bindings& p_bindings,
                                 Evaluation& p_evaluation) const;
    //! A quantifier, from its variable number @p p_index.
    [[nodiscard]] Truth quantify(Formula const& p_formula,
                                 std::size_t p_index,
                                 Bindings& p_bindings,
                                 Evaluation& p_evaluation) const;
    //! What the observer says, or unknown for a belief too old.
    [[nodiscard]] Truth see(Observer const& p_observer,
                            Atom const& p_atom,
                            CellContext const& p_context) const;
    //! The value the files of rules give.
    [[nodiscard]] Truth infer(Atom const& p_atom,
                              Evaluation& p_evaluation) const;
    //! What the files of rules read: seen, told, facts and kinds.
    [[nodiscard]] std::vector<ObservedAtom>
    getGiven(CellContext const& p_context) const;
    //! Looks for the objects and constants of a type.
    [[nodiscard]] std::vector<std::string>
    findNames(std::string_view p_type) const;
    //! Calls @p p_visit with each atom of a predicate; the arguments of
    //! @p p_pattern that are objects stay.
    void forEachAtom(Atom const& p_pattern,
                     std::vector<std::string> const& p_types,
                     std::function<void(Atom const&)> const& p_visit) const;

    PlanningDomain const& m_domain;        //!< Observers and C++ rules.
    DomainSchema m_schema;                 //!< Of the PDDL file.
    std::vector<PlanningObject> m_objects; //!< Of the world.
    std::vector<Literal> m_facts;          //!< Of the scenario.
    std::shared_ptr<RuleBook> m_rules;     //!< Of a file, or null.
    //! Id of each object, by name.
    std::map<std::string, std::string, std::less<>> m_ids;
    //! See @ref getNames.
    std::map<std::string, std::vector<std::string>, std::less<>> m_names;
    //! See @ref setMaxAge.
    Seconds m_max_age{ std::numeric_limits<double>::infinity() };
};

} // namespace robotik
