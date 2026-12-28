// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Pddl.hpp
//! Describes the objects, questions and actions used by the planner. It reads
//! them from a PDDL file, the text format used to describe planning problems.
//!
//! The domain file is written in PDDL and solved by the planner. RobotIK
//! reads the part it needs to build problems and check the plan: types,
//! constants, predicates and the plain effects of the actions. Names are
//! lower case, as PDDL does not tell case apart.
//!
//! @par Contract
//! - Promises: @c parseDomain and @c parseLiteral return a @c Result with the
//!   line of the error.
//! - Expects: names in lower case.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Value of a predicate in the beliefs. Unknown is false for the planner
//! (closed world) and is not a failure when an effect is checked.
//!
//! @code
//! domain.observe("on_table", [](robotik::CellContext const& p_context,
//! robotik::Args p_args) {
//!     auto const* o = p_context.beliefs.find(p_args[0]);
//!     if (o == nullptr || !o->observed())
//!         return robotik::Truth::Unknown;
//!     return robotik::truth(o->position.z < 0.05);
//! });
//! @endcode
// ****************************************************************************
enum class Truth : std::uint8_t
{
    False,   //!< The predicate does not hold.
    True,    //!< The predicate holds.
    Unknown, //!< The beliefs cannot tell.
};

// ----------------------------------------------------------------------------
//! @param p_value A boolean.
//! @return @c Truth::True or @c Truth::False.
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr Truth truth(bool p_value)
{
    return p_value ? Truth::True : Truth::False;
}

//! @return The same value: an observer may answer a @c bool or a @ref Truth.
[[nodiscard]] constexpr Truth truth(Truth p_value)
{
    return p_value;
}

// ----------------------------------------------------------------------------
//! @param p_truth Value to name.
//! @return "true", "false" or "unknown".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(Truth p_truth);

// ****************************************************************************
//! A predicate applied to objects: @c (in red_cube box). In an action schema
//! an argument may be a parameter (@c ?o).
//!
//! @code
//! robotik::Atom const a{ "in", { "red_cube", "box" } };
//! robotik::toPddl(a);   // "(in red_cube box)"
//! robotik::toString(a); // "(in red_cube box)"
//! @endcode
// ****************************************************************************
struct Atom
{
    //! Predicate name.
    std::string predicate;
    //! Arguments: object names, or parameters @c ?x in a schema.
    std::vector<std::string> args;

    //! Compares the predicate, then the arguments.
    auto operator<=>(Atom const&) const = default;
};

//! @return @c "(in red_cube box)".
[[nodiscard]] std::string toPddl(Atom const& p_atom);
//! @return @c "(in red_cube box)", or @c "hand_empty" without argument: the
//!   way a scenario writes it, for the messages, the interface and the
//!   reports.
[[nodiscard]] std::string toString(Atom const& p_atom);

// ****************************************************************************
//! An atom or its negation.
//!
//! @code
//! robotik::Literal const goal =
//!     robotik::parseLiteral("(not (in red_cube box))").take();
//! goal.positive;           // false
//! robotik::toPddl(goal);   // "(not (in red_cube box))"
//! @endcode
// ****************************************************************************
struct Literal
{
    //! The atom.
    Atom atom;
    //! False for @c not atom.
    bool positive = true;

    //! Compares the atom, then the polarity.
    auto operator<=>(Literal const&) const = default;
};

//! An atom and its value in the beliefs.
using ObservedAtom = std::pair<Atom, Truth>;

// ****************************************************************************
//! A typed parameter of a predicate or an action (name without @c ?).
//!
//! @code
//! // (:action pick :parameters (?o - block) ...)
//! robotik::Parameter const p{ "o", "block" };
//! @endcode
// ****************************************************************************
struct Parameter
{
    //! Name without @c ?.
    std::string name;
    //! PDDL type (@c object when not given).
    std::string type;

    //! Compares the name, then the type.
    bool operator==(Parameter const&) const = default;
};

// ****************************************************************************
//! What to reach: literals that must be true together. The goal of a role, of
//! a person, of a program and of a plan is this one type.
//!
//! An argument may be a variable, @c ?cup: any object that fits, the same one
//! in every literal. Nobody has to know its name: the planner chooses it from
//! what the robot believes when it plans, and may choose another one when it
//! plans again. What the planner reached is what the beliefs are asked at the
//! end: there is one goal, not a text for one and a list for the other.
//!
//! @code
//! // This cube in the box, then: a clean cup, whichever, on this table.
//! auto box = robotik::parseGoal("(in red_cube box)").take();
//! auto cup = robotik::parseGoal(
//!     "(exists (?c - cup) (and (clean ?c) (on ?c table1)))").take();
//! cup.literals.size();     // 2
//! cup.variables[0].type;   // "cup"
//! @endcode
//!
//! A goal says what is true at the end. To say which object, by what is true
//! before, write it in @c (now ...): the cup that is on table2 now, on table1.
//!
//! @code
//! auto moved = robotik::parseGoal(
//!     "(and (now (on ?c table2)) (on ?c table1))").take();
//! moved.now.size();        // 1: read once, to choose the cup
//! moved.literals.size();   // 1: to reach
//! @endcode
//!
//! Without a variable, @c now is a condition to start: the goal fails at once
//! when the robot does not believe it.
//!
//! For another shape (@c forall, @c or), write a @c :derived rule in the
//! domain and name it here: @c (all_tidy).
// ****************************************************************************
struct Goal
{
    //! Conjunction to reach; an argument is an entity id or a variable.
    std::vector<Literal> literals{};
    //! Type of the variables. One that is not here takes the type that its
    //! predicate gives it (@ref Knowledge::complete).
    std::vector<Parameter> variables{};
    //! What is true of the objects when the robot turns to this goal. It
    //! chooses them, once: they stay the same in the whole goal, whatever
    //! moves and whatever is planned again.
    std::vector<Literal> now{};

    //! Compares the literals, the variables, then the description.
    bool operator==(Goal const&) const = default;
};

//! @return True when there is nothing to reach.
[[nodiscard]] inline bool isEmpty(Goal const& p_goal)
{
    return p_goal.literals.empty();
}

// ----------------------------------------------------------------------------
//! @param p_goal A goal with a variable.
//! @param p_variable Its name, without @c ?.
//! @param p_object The object it is.
//! @return The goal for this object. What @ref Goal::now said of it alone is
//!   left out: it chose the object, and may be false later. All of it is left
//!   out once no object remains to choose.
// ----------------------------------------------------------------------------
[[nodiscard]] Goal
choose(Goal p_goal, std::string_view p_variable, std::string const& p_object);

// ----------------------------------------------------------------------------
//! The next object to choose before a plan: a variable that @ref Goal::now
//! describes, and that the end names too. A variable of @ref Goal::now alone
//! only helps to describe the others ("near a book", whichever): nobody has to
//! choose it.
//! @return The first one, or nothing.
// ----------------------------------------------------------------------------
[[nodiscard]] std::optional<Parameter> findSubject(Goal const& p_goal);

//! @return What @ref Goal::now says, with its variables and nothing of the end.
[[nodiscard]] Goal getDescription(Goal const& p_goal);

//! @return The end to reach, without @ref Goal::now: it was read.
[[nodiscard]] Goal endDescription(Goal p_goal);

//! @return True when @ref Goal::now names this variable (without @c ?).
[[nodiscard]] bool isDescribed(Goal const& p_goal, std::string_view p_variable);

//! @return @c "(in red_cube box) and (at station)", as a person reads it.
[[nodiscard]] std::string toString(Goal const& p_goal);
//! @return The formula for the planner, @c "(exists (?c - cup) (and ...))".
[[nodiscard]] std::string toPddl(Goal const& p_goal);

// ----------------------------------------------------------------------------
//! Reads a goal in the PDDL notation: a literal, @c (and ...) of literals, or
//! @c (exists (?c - cup) ...) of them. The variables may also stand alone,
//! @c (on ?cup table1). A literal in @c (now ...) is not to reach: it is true
//! before, and says which object.
//! @param p_text The goal.
//! @return The goal; fails for another formula, with what to write instead.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Goal> parseGoal(std::string_view p_text);

//! Same for a list of literals, as a scenario writes it: all of them together.
//! A variable is the same object in all of them.
[[nodiscard]] Result<Goal> parseGoal(std::span<std::string const> p_literals);

// ----------------------------------------------------------------------------
//! Reads a literal of a scenario, in the PDDL notation. Names are
//! lower-cased.
//! @param p_text @c "(in red_cube box)", @c "(not (in red_cube box))",
//!   @c "(hand_empty)" or @c "hand_empty".
//! @return The literal; fails on a malformed literal, and on the older
//!   form @c in(red_cube, box) with the way to write it.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Literal> parseLiteral(std::string_view p_text);

// ----------------------------------------------------------------------------
//! Reads a literal whose arguments may be variables: what a role serves,
//! @c (on ?cup table1) ("any cup, on this table").
//! @param p_text As for @ref parseLiteral, an argument may start with @c ?.
//! @return The literal, its variables with their @c ?.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Literal> parsePattern(std::string_view p_text);
//! @return @c "(not (in red_cube box))".
[[nodiscard]] std::string toPddl(Literal const& p_literal);
//! @return @c "(not (in red_cube box))", or @c "(not hand_empty)".
[[nodiscard]] std::string toString(Literal const& p_literal);

// ****************************************************************************
//! One action of a plan: @c (pick red_cube).
//!
//! @code
//! for (robotik::GroundAction const& step : result.steps)
//!     std::cout << step.start << ": " << robotik::toPddl(step) << '\n';
//! @endcode
// ****************************************************************************
struct GroundAction
{
    //! Action name of the domain.
    std::string name;
    //! Object names, in the order of the parameters.
    std::vector<std::string> args;
    //! Start in the plan: the time of a temporal plan (s, as the domain
    //! counts it), the position in a sequential one (0, 1, 2...).
    double start = 0.0;
    //! Duration in a temporal plan; 0 for a plain action.
    double duration = 0.0;

    //! @return True for the same action and arguments (the timing is not
    //!   compared).
    bool operator==(GroundAction const& p_other) const
    {
        return name == p_other.name && args == p_other.args;
    }
};

//! @return @c "(pick red_cube)".
[[nodiscard]] std::string toPddl(GroundAction const& p_action);

// ****************************************************************************
//! A condition of the domain on other predicates: the body of a @c :derived
//! rule. @ref Knowledge computes it from what the robot believes, so that
//! the robot and the planner read one rule.
//!
//! @code
//! // (exists (?b - box) (and (inside ?t ?b) (belongs ?t ?b)))
//! robotik::Formula const& body = domain.predicates.at("tidy").rules[0].body;
//! body.kind;                         // robotik::Formula::Kind::Exists
//! body.parts[0].parts[0].atom.args;  // { "?t", "?b" }
//! @endcode
// ****************************************************************************
struct Formula
{
    //! What the formula says of its parts.
    enum class Kind : std::uint8_t
    {
        Atom,   //!< @ref atom holds.
        Equal,  //!< The two arguments of @ref atom are the same object.
        Not,    //!< The part does not hold.
        And,    //!< Every part holds.
        Or,     //!< One part holds at least.
        Imply,  //!< The second part holds when the first one does.
        Exists, //!< The part holds for one value of @ref variables at least.
        Forall, //!< The part holds for every value of @ref variables.
        Other,  //!< A number, a preference: RobotIK does not compute it.
    };

    Kind kind = Kind::Other;            //!< What it says.
    Atom atom{};                        //!< For @c Atom and @c Equal.
    std::vector<Parameter> variables{}; //!< For @c Exists and @c Forall.
    std::vector<Formula> parts{};       //!< The formulas inside.
};

// ****************************************************************************
//! One @c :derived rule: the predicate holds for these parameters when the
//! body does. Several rules of one predicate: one is enough.
//!
//! @code
//! // (:derived (tidy ?t - toy) (exists (?b - box) ...))
//! rule.parameters[0].name; // "t"
//! @endcode
// ****************************************************************************
struct DerivedRule
{
    std::vector<Parameter> parameters{}; //!< Those of the predicate.
    Formula body{};                      //!< What must hold.
};

// ****************************************************************************
//! A predicate declared in @c :predicates.
//!
//! @code
//! // (:predicates
//! //   (in ?o - block ?c - container)   ; resting inside the container
//! auto const& in = domain.predicates.at("in");
//! in.types;   // { "block", "container" }
//! in.comment; // "resting inside the container"
//! @endcode
// ****************************************************************************
struct PredicateSchema
{
    //! Predicate name.
    std::string name;
    //! Type of each argument.
    std::vector<std::string> types;
    //! The comment after the predicate, on its line of @c :predicates; empty
    //! without. Its meaning in words, for a language model (the text of the
    //! beliefs, the description of a goal a person may ask).
    std::string comment;
    //! Defined by a @c :derived rule: the planner computes it.
    bool derived = false;
    //! Its @c :derived rules, in the order of the file.
    std::vector<DerivedRule> rules{};
};

// ****************************************************************************
//! An action of the domain, as RobotIK reads it.
//!
//! @code
//! robotik::ActionSchema const& pick = domain.actions.at("pick");
//! for (robotik::Literal const& e : pick.effects)
//!     std::cout << e.toString() << '\n'; // e.g. "holding(?o)"
//! @endcode
// ****************************************************************************
struct ActionSchema
{
    //! Action name.
    std::string name;
    //! Typed parameters, in order.
    std::vector<Parameter> parameters;
    //! Plain effects (@c at @c end for a durative action): what the executor
    //! checks once the action is done. Arguments are parameters (@c ?o) or
    //! constants.
    std::vector<Literal> effects;
    //! Some effects are conditional, quantified or numeric: not checked.
    bool partial = false;
    //! Plain preconditions: the literals of the precondition, or the
    //! @c at @c start and @c over @c all conditions of a durative action.
    //! Arguments are parameters (@c ?o) or constants. Used to grow a
    //! reactive tree backwards from the goal (Backchaining.hpp).
    std::vector<Literal> preconditions;
    //! Some conditions are disjunctive, quantified, numeric or @c at
    //! @c end: they are not in @ref preconditions.
    bool partial_preconditions = false;
    //! Declared with @c :durative-action.
    bool durative = false;
    // ------------------------------------------------------------------------
    //! Atoms one end of the action reads and changes, whatever their
    //! polarity or nesting (numeric fluents included). A quantified variable
    //! stays @c ?x: it matches any object. Used to tell which steps of a plan
    //! are independent (PlanGraph.hpp).
    // ------------------------------------------------------------------------
    struct Phase
    {
        //! Atoms the conditions read.
        std::vector<Atom> reads;
        //! Atoms the effects change.
        std::vector<Atom> writes;
    };
    //! Start: the precondition, or @c at @c start and @c over @c all
    //! conditions and @c at @c start effects of a durative action.
    Phase start;
    //! End: the effects, or @c at @c end and @c over @c all conditions and
    //! @c at @c end effects of a durative action.
    Phase end;
};

// ****************************************************************************
//! What RobotIK reads of a PDDL domain.
//!
//! @code
//! robotik::DomainSchema const domain = robotik::parseDomain(text).take();
//! bool const ok = robotik::isA(domain, "cube", "block");
//! for (auto const& [name, action] : domain.actions)
//!     std::cout << name << ": " << action.parameters.size() << " parameters\n";
//! @endcode
// ****************************************************************************
struct DomainSchema
{
    //! Domain name.
    std::string name;
    //! Each type and its parent; the root is @c object.
    std::map<std::string, std::string, std::less<>> types;
    //! Constants of the domain and their type.
    std::map<std::string, std::string, std::less<>> constants;
    //! Predicates by name.
    std::map<std::string, PredicateSchema, std::less<>> predicates;
    //! Actions by name.
    std::map<std::string, ActionSchema, std::less<>> actions;
};

// ----------------------------------------------------------------------------
//! Reads a domain. The planner checks the full syntax; this reads the
//! sections above and ignores the rest.
//! @param p_text PDDL text of the domain.
//! @return The schema; fails on unbalanced parentheses or a missing
//!   @c define / @c domain.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<DomainSchema> parseDomain(std::string_view p_text);

// ----------------------------------------------------------------------------
//! @param p_schema Domain read by @ref parseDomain.
//! @param p_type Type to test.
//! @param p_ancestor Possible ancestor.
//! @return True when @p_type is @p_ancestor or derives from it.
// ----------------------------------------------------------------------------
[[nodiscard]] bool isA(DomainSchema const& p_schema,
                       std::string_view p_type,
                       std::string_view p_ancestor);

// ----------------------------------------------------------------------------
//! @param p_text Any text.
//! @return Lower case copy (PDDL names do not tell case apart).
// ----------------------------------------------------------------------------
[[nodiscard]] std::string lowerCase(std::string_view p_text);

// ----------------------------------------------------------------------------
//! @param p_name Name of an object, a predicate, an action.
//! @return True for a name that PDDL accepts: a letter, then letters, digits,
//!   '_' or '-'.
// ----------------------------------------------------------------------------
[[nodiscard]] bool isPddlName(std::string_view p_name);

} // namespace robotik
