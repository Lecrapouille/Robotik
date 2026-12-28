// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanningDomain.hpp
//! Connects the questions and actions of a planning file to the robot estimates
//! and skills.
//!
//! The domain file holds the types, predicates and actions; the world gives
//! the objects (entities with a @c kind); the scenario gives the goal. The
//! scenario logic only links names:
//!
//! @code
//! void setup(robotik::SimulatedMission& p_mission) override
//! {
//!     robotik::PlanningDomain& domain = p_mission.planning();
//!     // State: computed on the beliefs, never on the ground truth.
//!     domain.observe("holding", robotik::observers::isHolding); // ready made
//!     domain.observe("open", [](robotik::CellContext const& p_context,
//!                               robotik::Args p_args) {
//!         return p_context.beliefs.recall("open_" + p_args[0]) > 0.0;
//!     });
//!     // Action -> behavior tree nodes; {0} is the first argument. Without
//!     // this line, (pick ?c) runs the skill Pick(?c).
//!     domain.bind("pick", { "Approach({0})", "Reach({0})", "Grasp({0})" });
//!     // Or the whole action here, and nothing about it in the file.
//!     domain.action({ .name = "drop",
//!                     .parameters = "?c - cube",
//!                     .precondition = { "(holding ?c)" },
//!                     .effect = { "(not (holding ?c))", "(hand_empty)" },
//!                     .run = { "Release(?c)" } });
//!     // A node reading a blackboard value: parameters set it per step.
//!     domain.bind("dip", { "Dip" }, { { "color", "{0}" } });
//! }
//! @endcode
//!
//! Arguments are entity ids as written in the world file. The types, the
//! predicates and the rules stay in the file: a scenario, a rule and a
//! language model name them too. Every predicate needs an observer, a rule, a fact of the scenario or a @c :derived rule, and
//! every action a skill of its name or a binding: the scenario is refused
//! otherwise.
//!
//! @par Contract
//! - Promises: observers read beliefs, never the truth.
//! - Expects: every predicate has an observer, a fact or a derived rule.
//! - Errors: an argument index out of range throws @c std::out_of_range.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/Words.hpp"

#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

class Beliefs;

//! Value of a predicate for these arguments, from the beliefs. Return
//! @c Truth::Unknown when the beliefs cannot tell.
using Observer = std::function<Truth(CellContext const&, Args)>;

//! How much work a goal is for the robot now, from the beliefs: a distance, a
//! time. Only the order between two goals counts. Nothing when the beliefs
//! cannot tell.
using Estimate = std::function<std::optional<double>(CellContext const&, Args)>;

// ****************************************************************************
//! What a C++ rule may read: the other predicates, whatever gives them, and
//! the objects of a type. Arguments are entity ids.
//!
//! @code
//! robotik::Truth const known = facts.is("inside", { "ball", "bin" });
//! for (std::string const& toy : facts.getObjects("toy"))
//!     count += facts.is("tidy", { toy }) == robotik::Truth::True ? 1 : 0;
//! @endcode
// ****************************************************************************
class Facts
{
public:

    //! Value of an atom: its predicate, its arguments.
    using Reader =
        std::function<Truth(std::string_view, std::vector<std::string>)>;
    //! Objects of a type.
    using Lister = std::function<std::vector<std::string>(std::string_view)>;

    //! Made by @ref Knowledge for each rule it computes, or by a test.
    Facts(CellContext const& p_context, Reader p_reader, Lister p_lister)
        : m_context(p_context),
          m_reader(std::move(p_reader)),
          m_lister(std::move(p_lister))
    {
    }

    //! @return What the robot believes of an atom.
    [[nodiscard]] Truth is(std::string_view p_predicate,
                           std::vector<std::string> p_args) const
    {
        return m_reader(p_predicate, std::move(p_args));
    }

    //! @return The entity ids of the objects of a PDDL type.
    [[nodiscard]] std::vector<std::string>
    getObjects(std::string_view p_type) const
    {
        return m_lister(p_type);
    }

    //! @return Beliefs and time, for what no predicate says.
    [[nodiscard]] CellContext const& getContext() const
    {
        return m_context;
    }

private:

    CellContext const& m_context; //!< See @ref getContext.
    Reader m_reader;              //!< See @ref is.
    Lister m_lister;              //!< See @ref getObjects.
};

//! Value of a predicate from other predicates, in C++.
using Derivation = std::function<Truth(Facts const&, Args)>;

// ****************************************************************************
//! Behavior tree nodes run for one action of the plan, in order.
//!
//! @code
//! // (pick red_cube) runs Approach(red_cube), then Grasp(red_cube).
//! robotik::ActionBinding const pick{ { "Approach({0})", "Grasp({0})" }, {} };
//! @endcode
// ****************************************************************************
struct ActionBinding
{
    //! Node names; @c {0}, @c {1}... are replaced by the arguments.
    std::vector<std::string> nodes;
    //! Blackboard values of the step (@c {0} replaced as well).
    std::vector<std::pair<std::string, std::string>> parameters;
};

// ****************************************************************************
//! An action written in C++: what it needs, what it changes, and the skills
//! that do it, together. The planner reads the same PDDL as from a file.
//!
//! The usual place of an action is the domain file, which a person who does
//! not write C++ may change, and another planner may read; its skills are then
//! named by @ref PlanningDomain::bind. Write the action here when it exists
//! only with its skills: a rename is then done in one place.
//!
//! @code
//! // Takes a toy, wherever it is.
//! p_domain.action({ .name = "pick",
//!                   .parameters = "?t - toy",
//!                   .precondition = { "(hand_empty)" },
//!                   .effect = { "(holding ?t)", "(not (hand_empty))" },
//!                   .run = { "Hover(?t)", "Reach(?t)", "Grasp(?t)" } });
//! @endcode
//!
//! Limits: a durative action, or a blackboard value for a step, needs the file
//! and @ref PlanningDomain::bind.
// ****************************************************************************
struct ActionSpec
{
    //! PDDL name; no action of the file has it.
    std::string name;
    //! Typed parameters, as in PDDL: @c "?t - toy ?b - box". Empty: none.
    std::string parameters{};
    //! PDDL formulas that are all true before the action.
    std::vector<std::string> precondition{};
    //! PDDL formulas that the action makes true together; @c (not ...) removes
    //! a fact.
    std::vector<std::string> effect;
    //! Behavior tree nodes, run in order, which name the parameters. Empty:
    //! the skill of the same name, @c Pick(?t) for @c pick.
    std::vector<std::string> run{};
};

// ****************************************************************************
//! A fact the robot cannot find by itself, and that a person may tell it.
//!
//! The last argument of the predicate is the unknown one: for
//! @c (expected ?c - cup ?p - place), the robot asks the place of a cup. One
//! value at a time: a new answer replaces the fact known for the same cup.
//!
//! @code
//! // "Where is the espresso?" -> (expected espresso table2)
//! domain.ask("expected", "Where is the {0}?");
//! @endcode
// ****************************************************************************
struct AskRule
{
    //! What the robot believed and must believe no more, now that a person
    //! told @p args: a place already searched may be searched again. It
    //! changes the beliefs it is given and nothing else: the mission also
    //! calls it on a copy, to know whether an answer would help before it
    //! asks.
    using Revise = std::function<void(Beliefs&, Args)>;

    //! PDDL predicate name.
    std::string predicate;
    //! The question; @c {0} is the first argument. A language model may say
    //! it with other words, in the language of the person.
    std::string question;
    //! Called with the arguments told; may be empty.
    Revise revise;
};

// ****************************************************************************
//! What the robot does to know a fact that it can see by itself.
//!
//! @code
//! // Is the cup on table2? Go to table2: the camera tells.
//! domain.look("on", "(at {1})");
//! @endcode
// ****************************************************************************
struct LookRule
{
    //! PDDL predicate name of the unknown fact.
    std::string predicate;
    //! The goal to reach, after which the observer can answer; @c {0} is the
    //! first argument of the fact.
    std::string goal;
};

// ****************************************************************************
//! Observers and bindings of a scenario logic, keyed by PDDL name.
//!
//! The PDDL domain says what an action needs and what it changes; it cannot
//! say how to read a fact on this robot, nor which skills move it. This
//! class holds the two answers that only the scenario logic knows. Filled by the
//! scenario logic in @ref ScenarioLogic::setup (see the file comment), then read by the
//! @ref PlanExecutor. It computes no effect and no ordering: an action written
//! here (@ref action) becomes PDDL as those of the file, so a plan depends on
//! one text, that of the domain.
// ****************************************************************************
class PlanningDomain
{
public:

    // -------------------------------------------------------------------------
    //! Tells how to read a predicate on the beliefs. Replaces a previous
    //! observer of the same predicate. The usual ones are ready made
    //! (@ref robotik::observers).
    //! @param p_predicate PDDL predicate name.
    //! @param p_observer Function of a @ref CellContext and @ref Args; it
    //!   answers a @c bool, or a @ref Truth when the beliefs may not tell.
    // -------------------------------------------------------------------------
    template <typename F>
    void observe(std::string_view p_predicate, F p_observer)
    {
        m_observers[lowerCase(p_predicate)] =
            [read = std::move(p_observer)](CellContext const& p_context,
                                           Args p_args)
        { return truth(read(p_context, p_args)); };
    }

    // -------------------------------------------------------------------------
    //! Tells how to compute a predicate from others. Prefer a @c :derived
    //! rule of the PDDL domain when a formula is enough: the planner then
    //! knows which actions change the predicate. A C++ rule gives it the
    //! value of now only. Use it for what a formula cannot say: a count, a
    //! distance, the hour. An observer of the same predicate wins.
    //! @code
    //! p_domain.derive("full", [](robotik::Facts const& f, robotik::Args a)
    //! {
    //!     auto const toys = f.getObjects("toy");
    //!     return std::ranges::count_if(toys, [&](auto& t)
    //!         { return f.is("inside", { t, a[0] }) == robotik::Truth::True;
    //!         }) >= 4;
    //! });
    //! @endcode
    //! @param p_predicate PDDL predicate name.
    //! @param p_derivation Function of @ref Facts and @ref Args; it answers a
    //!   @c bool or a @ref Truth.
    // -------------------------------------------------------------------------
    template <typename F>
    void derive(std::string_view p_predicate, F p_derivation)
    {
        m_derivations[lowerCase(p_predicate)] =
            [compute = std::move(p_derivation)](Facts const& p_facts,
                                                Args p_args)
        { return truth(compute(p_facts, p_args)); };
    }

    // -------------------------------------------------------------------------
    //! @param p_predicate PDDL predicate name.
    //! @return Its C++ rule, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] Derivation const*
    findDerivation(std::string_view p_predicate) const;

    // -------------------------------------------------------------------------
    //! @return Every C++ rule, by predicate name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, Derivation, std::less<>> const&
    getDerivations() const
    {
        return m_derivations;
    }

    // -------------------------------------------------------------------------
    //! Tells which nodes run an action. Replaces a previous binding. Not
    //! needed when one skill does the action: @c (pick_up ?c) runs the skill
    //! @c PickUp(?cup) by itself.
    //! @param p_action PDDL action name.
    //! @param p_nodes Node names, run in order; @c {0} is the first argument.
    //! @param p_parameters Blackboard values set for the step.
    // -------------------------------------------------------------------------
    void
    bind(std::string_view p_action,
         std::vector<std::string> p_nodes,
         std::vector<std::pair<std::string, std::string>> p_parameters = {});

    // -------------------------------------------------------------------------
    //! Adds an action to the domain, with the skills that do it (see
    //! @ref ActionSpec).
    //! @param p_action What it needs, what it changes, what it runs.
    //! @throws std::invalid_argument for a text that is not PDDL, a skill that
    //!   names an unknown parameter, or a name taken here. An unknown
    //!   predicate, or a name taken in the file, is found when the mission
    //!   starts, with the errors of the file.
    // -------------------------------------------------------------------------
    void action(ActionSpec const& p_action);

    // -------------------------------------------------------------------------
    //! Says which predicates this program names in C++. When the mission
    //! starts, the domain must have them, with these types and these parents.
    //! @code
    //! p_mission.planning().expect(cafe::on, cafe::clean);
    //! @endcode
    //! @param p_predicates Each one a @ref Predicate.
    // -------------------------------------------------------------------------
    template <typename... PREDICATES>
    void expect(PREDICATES const&... p_predicates)
    {
        (m_expected.push_back(p_predicates.getSchema()), ...);
    }

    // -------------------------------------------------------------------------
    //! Offers a predicate as a goal a person may ask for in words: the
    //! dialog makes the tool @c achieve_<predicate>, described by the
    //! comment after the predicate in the domain file. A predicate not
    //! offered stays internal (@c seen, @c hand_empty).
    //! @code
    //! p_domain.offer("in"); // "put the red cube in the box"
    //! @endcode
    //! @param p_predicate PDDL predicate name; the dialog checks it against
    //!   the domain when the mission starts.
    //! @throws std::logic_error when the predicate is already offered.
    // -------------------------------------------------------------------------
    void offer(std::string p_predicate);

    // -------------------------------------------------------------------------
    //! Tells that a person may teach this predicate to the robot. The robot
    //! asks when no plan reaches a goal, about the objects of that goal; a
    //! person may also say it first ("the espresso is on table2"). The
    //! predicate needs no observer: it is false until somebody tells it, or
    //! until the scenario gives it as a fact.
    //! @param p_predicate PDDL predicate name, with one argument at least.
    //! @param p_question The question, @c {0} is the first argument.
    //! @param p_revise Beliefs to change once told; may be empty.
    //! @throws std::logic_error when the predicate is already asked.
    // -------------------------------------------------------------------------
    void ask(std::string p_predicate,
             std::string p_question,
             AskRule::Revise p_revise = {});

    // -------------------------------------------------------------------------
    //! Tells how the robot finds by itself whether a fact is true. When a goal
    //! describes its object by a fact that the observer answers @c Unknown
    //! (@ref Goal::now), the robot reaches this goal first, then reads the
    //! description again. It does so before it asks a person, and once per
    //! place to look at.
    //! @param p_predicate PDDL predicate name, whose observer may answer
    //!   @ref Truth::Unknown.
    //! @param p_goal PDDL goal, with @c {0}, @c {1}... for the arguments of the
    //!   fact; checked when the mission starts.
    //! @throws std::logic_error when the predicate has such a goal already.
    // -------------------------------------------------------------------------
    void look(std::string_view p_predicate, std::string p_goal);

    // -------------------------------------------------------------------------
    //! Tells how much work a goal is. A robot with several goals to choose
    //! from (@c RoleSpec::keep) takes the smallest: the nearest toy first.
    //! It is a hint, never a condition: a goal without estimate comes last.
    //! @code
    //! p_domain.estimate("tidy", [](CellContext const& c, Args a)
    //!                   { return distanceTo(c, a[0]); });
    //! @endcode
    //! @param p_predicate PDDL predicate name.
    //! @param p_estimate Function computing it; called at a decision, not at
    //!   each control period.
    // -------------------------------------------------------------------------
    void estimate(std::string_view p_predicate, Estimate p_estimate);

    // -------------------------------------------------------------------------
    //! @param p_predicate PDDL predicate name.
    //! @return Its estimate, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] Estimate const*
    findEstimate(std::string_view p_predicate) const;

    // -------------------------------------------------------------------------
    //! @param p_predicate PDDL predicate name.
    //! @return Its observer, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] Observer const* observer(std::string_view p_predicate) const;

    // -------------------------------------------------------------------------
    //! @param p_action PDDL action name.
    //! @return Its binding, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] ActionBinding const* binding(std::string_view p_action) const;

    // -------------------------------------------------------------------------
    //! @return Every observer, by predicate name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, Observer, std::less<>> const&
    observers() const
    {
        return m_observers;
    }

    // -------------------------------------------------------------------------
    //! @return Every binding, by action name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, ActionBinding, std::less<>> const&
    bindings() const
    {
        return m_bindings;
    }

    // -------------------------------------------------------------------------
    //! @return The PDDL of the actions written in C++, by name.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::map<std::string, std::string> const& getActions() const
    {
        return m_actions;
    }

    // -------------------------------------------------------------------------
    //! @return The predicates offered to a person, in the order offered.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> const& getOffered() const
    {
        return m_offered;
    }

    //! @return The predicates that C++ names, in the order declared.
    [[nodiscard]] std::vector<ExpectedPredicate> const& getExpected() const
    {
        return m_expected;
    }

    // -------------------------------------------------------------------------
    //! @return What a person may tell the robot, in the order declared.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<AskRule> const& getAsked() const
    {
        return m_asked;
    }

    //! @return How the robot finds facts by itself, in the order declared.
    [[nodiscard]] std::vector<LookRule> const& getLooks() const
    {
        return m_looks;
    }

    // -------------------------------------------------------------------------
    //! Forgets every observer, action, offered goal and question.
    // -------------------------------------------------------------------------
    void clear()
    {
        m_observers.clear();
        m_bindings.clear();
        m_actions.clear();
        m_expected.clear();
        m_offered.clear();
        m_asked.clear();
        m_looks.clear();
        m_estimates.clear();
        m_derivations.clear();
    }

private:

    //! Observers by predicate name.
    std::map<std::string, Observer, std::less<>> m_observers;
    //! Bindings by action name.
    std::map<std::string, ActionBinding, std::less<>> m_bindings;
    //! PDDL of the actions written in C++, by name.
    std::map<std::string, std::string> m_actions;
    //! Predicates that C++ names.
    std::vector<ExpectedPredicate> m_expected;
    //! Predicates offered to a person as goals.
    std::vector<std::string> m_offered;
    //! Predicates a person may tell.
    std::vector<AskRule> m_asked;
    //! Goals that make a fact visible.
    std::vector<LookRule> m_looks;
    //! Work of the goals, by predicate name.
    std::map<std::string, Estimate, std::less<>> m_estimates;
    //! C++ rules, by predicate name.
    std::map<std::string, Derivation, std::less<>> m_derivations;
};

// ----------------------------------------------------------------------------
//! Replaces @c {0}, @c {1}... in a pattern by the arguments.
//!
//! @code
//! robotik::expand("Grasp({0})", args); // "Grasp(red_cube)" for args = {
//! "red_cube" }
//! @endcode
//!
//! @param p_pattern Text holding @c {N} marks.
//! @param p_args Arguments; @c {N} takes the N-th one.
//! @return The expanded text.
//! @throws std::out_of_range when an index has no argument.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string expand(std::string_view p_pattern,
                                 std::span<std::string const> p_args);

} // namespace robotik
