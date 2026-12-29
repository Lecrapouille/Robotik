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
//! -# a file of rules (@c rules:, @ref robotik::InferenceEngine);
//! -# a @c :derived rule of the PDDL domain;
//! -# what persons told, and the facts of the scenario.
//!
//! One per mission: the domain, the objects and the rules are read once, when
//! the mission starts. It needs no planner: a robot driven by a behavior tree
//! or by a GRAFCET reasons with the same words.
//!
//! @par Contract
//! - Promises: reads the beliefs, changes nothing. Three values: unknown is
//!   never taken for false, also through a rule. The case of the names does
//!   not matter, as in PDDL.
//! - Errors: files that do not agree with the world and the logic throw
//!   @c std::runtime_error when it is built, with every problem; a literal
//!   that does not fit the domain is a @c Result of
//!   @ref robotik::Knowledge::check.
//! - Not real time: called at the decisions of the mission; it allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <array>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class Beliefs;
class WorldFacts;
struct CellContext;

// ****************************************************************************
//! An entity of the world, as the mission names it: its id and its kind. The
//! mission makes them from the world; it does not see the world itself.
//!
//! @code
//! std::vector<robotik::PlanningEntity> const entities = {
//!     { "red_cube", "cube" }, { "box", "container" }, { "arm", "" } };
//! @endcode
// ****************************************************************************
struct PlanningEntity
{
    //! Entity id, as in the world file.
    std::string id;
    //! Its kind: a PDDL type of the domain; empty for an entity the planner
    //! does not name.
    std::string kind;
    //! Words people use for it ("the bin"), for the dialog; may be empty.
    std::vector<std::string> words{};
    //! Red, green, blue in [0, 1], for @c (red ?x); nothing: not known.
    std::optional<std::array<double, 3>> color{};
    //! Length along each axis, for @c (bigger ?x ?y); nothing: not known.
    std::optional<Vector3m> size{};
};

// ****************************************************************************
//! An object of the problem: a @ref PlanningEntity with a @c kind.
//!
//! @code
//! for (robotik::PlanningObject const& o : knowledge.getObjects())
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
//! One way to give an object to each variable of a goal
//! (@ref Knowledge::query).
//!
//! @code
//! for (robotik::Match const& match : knowledge.query(goal, context))
//!     std::cout << match.objects.at("cup") << '\n';   // "red_cup"
//! Cup const red = match.of(cup);                      // with Words.hpp
//! @endcode
// ****************************************************************************
struct Match
{
    //! Entity id of each variable, without its @c ?.
    std::map<std::string, std::string, std::less<>> objects{};
    //! True, or unknown when the robot does not know it for these objects.
    Truth value = Truth::True;

    //! @param p_variable An @ref Entity made with @ref any.
    //! @return The object it is here, with the same C++ type.
    //! @throws std::out_of_range for a variable that the goal does not have.
    template <typename ENTITY>
    [[nodiscard]] ENTITY of(ENTITY const& p_variable) const
    {
        return { objects.at(p_variable.id.substr(1U)) };
    }
};

// ****************************************************************************
//! What the robot believes, as facts of the PDDL domain (see the file
//! comment). Owned by the mission (@c Mission::getKnowledge); the planner, the
//! role, the dialog and the assertions share it.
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
class Knowledge: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! Reads the domain and the rules, and checks that they agree with the
    //! world and with the C++ code: each predicate has an observer, a rule, a
    //! fact or a question; each fact names objects of the world.
    //! @param p_spec Domain, facts and files of rules.
    //! @param p_entities The world: those with a @c kind are the objects.
    //! @param p_domain Observers and C++ rules; it outlives this object.
    //! @throws std::runtime_error that lists every problem.
    // -------------------------------------------------------------------------
    Knowledge(KnowledgeSpec const& p_spec,
              std::span<PlanningEntity const> p_entities,
              PlanningDomain const& p_domain);
    ~Knowledge();

    // -------------------------------------------------------------------------
    //! @param p_atom Its arguments: entity ids or PDDL names.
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
    //! @param p_literals Their arguments: entity ids or PDDL names.
    //! @param p_context Beliefs and time.
    //! @return Their values, in the same order.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Truth>
    evaluate(std::span<Literal const> p_literals,
             CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Same for a goal: one value for all its literals together, those of
    //! @ref Goal::now included. With variables, true when one choice of objects
    //! makes them all true.
    //! @param p_goal A goal that @ref complete accepts.
    //! @param p_context Beliefs and time.
    // -------------------------------------------------------------------------
    [[nodiscard]] Truth evaluate(Goal const& p_goal,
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
    //! Finds every group of objects that fits a description of several
    //! literals: the red cups that are on table2. An object is left as soon as
    //! one literal is false, so write the rarest one first.
    //! @param p_goal A goal that @ref complete accepts; all its literals are
    //!   read together, those of @ref Goal::now included.
    //! @param p_context Beliefs and time.
    //! @return Each choice that makes them true or unknown, in the order of the
    //!   world.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Match> query(Goal const& p_goal,
                                           CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Finds the objects that one variable may be, from what
    //! @ref Goal::now says. Each object comes once, whatever the number of
    //! other objects that make the description true: a cup near two books is
    //! one cup.
    //! @param p_goal A goal that @ref complete accepts.
    //! @param p_variable One of its variables (@ref findSubject).
    //! @param p_context Beliefs and time.
    //! @return Each object that fits or may fit, in the order of the world;
    //!   @ref Match::objects has this variable alone.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Match>
    findDescribed(Goal const& p_goal,
                  Parameter const& p_variable,
                  CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Finds what the robot must learn to know whether a goal holds.
    //! @param p_goal A goal that @ref complete accepts; all its literals are
    //!   read together, those of @ref Goal::now included.
    //! @param p_context Beliefs and time.
    //! @return The unknown facts, each one once, as entity ids. A fact is left
    //!   out when another literal is false for the same objects: to know it
    //!   would change nothing.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Atom>
    findUnknown(Goal const& p_goal, CellContext const& p_context) const;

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
    //! Checks each literal of a goal, and gives a type to each variable: the
    //! one written, else the narrowest one of the predicates that name it.
    //! @param p_goal A goal, as a person or a file wrote it.
    //! @return The goal for the planner, in lower case; fails with every
    //!   problem, also for a variable that no object of the world fits.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Goal> complete(Goal p_goal) const;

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

    //! @return Text of the domain file, with the actions written in C++.
    [[nodiscard]] std::string const& getText() const
    {
        return m_text;
    }

    //! @return Path of the domain file.
    [[nodiscard]] std::filesystem::path const& getFile() const
    {
        return m_file;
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
    [[nodiscard]] std::string getRuleError() const;

private:

    //! Questions asked together, with what was computed for them.
    struct Evaluation;
    //! The files of rules, with their last answers.
    class RuleBook;
    //! Object of each variable of a formula, with its @c ?.
    using Bindings = std::map<std::string, std::string, std::less<>>;

    //! Writes the actions of the scenario logic in the text of the domain.
    void addActions(std::vector<std::string>& p_errors);
    //! Compares the predicates that C++ names with those of the domain.
    void checkWords(std::vector<std::string>& p_errors) const;
    //! Checks the goals that make the robot see (@ref PlanningDomain::look).
    void checkLooks(std::vector<std::string>& p_errors) const;
    //! Lists the objects of the world, and what is wrong with them.
    void readWorld(std::span<PlanningEntity const> p_entities,
                   std::vector<std::string>& p_errors);
    //! Reads the files of rules and checks them against the domain.
    [[nodiscard]] Result<void>
    readRules(std::vector<std::filesystem::path> const& p_files);
    //! Finds the predicates that the descriptions of the entities give, for want
    //! of anything else: a color, @c bigger.
    void readWorldFacts(std::span<PlanningEntity const> p_entities);
    //! @return True for a predicate found by @ref readWorldFacts.
    [[nodiscard]] bool isFromWorld(std::string_view p_predicate) const;
    //! Lists the predicates that nothing gives, or that two things give.
    void checkSources(std::vector<std::string>& p_errors) const;
    [[nodiscard]] Truth evaluate(Atom const& p_atom,
                                 Evaluation& p_evaluation) const;
    [[nodiscard]] Truth evaluate(Formula const& p_formula,
                                 Bindings& p_bindings,
                                 Evaluation& p_evaluation) const;
    //! A goal, and the objects chosen until now.
    struct Search;
    //! Same as the public one, with objects chosen already.
    [[nodiscard]] Truth evaluate(Goal const& p_goal,
                                 Bindings p_chosen,
                                 Evaluation& p_evaluation) const;
    //! @return The entity id of a name of the PDDL problem.
    [[nodiscard]] std::string const& idOf(std::string const& p_name) const;
    //! Gives an object to the variables of a goal from number @p p_index.
    //! @return False when the visitor has seen enough.
    bool search(Search& p_search, std::size_t p_index, Truth p_value) const;
    //! Calls @p p_visit with each choice of objects that is not false, until
    //! it answers false.
    void
    forEachChoice(Goal const& p_goal,
                  Bindings p_chosen,
                  Evaluation& p_evaluation,
                  std::function<bool(Bindings const&, Truth)> p_visit) const;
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
    std::unique_ptr<RuleBook> m_rules;     //!< Of a file, or null.
    std::unique_ptr<WorldFacts> m_world;   //!< Colors and sizes.
    //! Predicates that @ref m_world answers.
    std::set<std::string, std::less<>> m_from_world;
    std::filesystem::path m_file;          //!< See @ref getFile.
    std::string m_text;                    //!< See @ref getText.
    //! Id of each object, by name.
    std::map<std::string, std::string, std::less<>> m_ids;
    //! See @ref getNames.
    std::map<std::string, std::vector<std::string>, std::less<>> m_names;
    //! See @ref setMaxAge.
    Seconds m_max_age{ std::numeric_limits<double>::infinity() };
};

} // namespace robotik
