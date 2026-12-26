// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Supervisor.hpp
//! Decides which goal a robot with a role works on, and by which method.
//!
//! The mission knows how to run a plan, a behavior tree or a GRAFCET. The
//! supervisor says which one, and what follows when it ends:
//!
//! @code
//! goal of the agenda (or a thing to keep true, the least work first)
//!   -> 1st recipe that achieves it and may start   -> goal seen true: done
//!   -> next recipe                                 -> failed: go on
//!   -> the planner, from the beliefs of now        -> no plan: ask a person
//! @endcode
//!
//! @par Contract
//! - Promises: one method drives the robot at a time; the skills of the
//!   previous one are cancelled first. A recipe that ends well is believed
//!   only if the beliefs do not contradict its goal. Each try is kept
//!   (@ref robotik::Attempt).
//! - Expects: @ref robotik::Supervisor::check once the skills, the observers
//!   and the bindings are there.
//! - Errors: a recipe that cannot run is a @c std::runtime_error of
//!   @ref robotik::Supervisor::check, never a surprise during the run.
//! - Not real time: it runs at the decisions of the mission, and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Mission/Agenda.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

class MethodRunner;
class Mission;
class MissionDialog;

// ****************************************************************************
//! Reaches the goals of the @ref Agenda, one after the other (see the file
//! comment). Owned by the @ref Mission, which gives it each decision.
// ****************************************************************************
class Supervisor
{
public:

    //! Tries kept at most: a robot that runs for months does not fill its
    //! memory.
    static constexpr std::size_t MAX_ATTEMPTS = 1000U;

    // -------------------------------------------------------------------------
    //! @param p_mission Beliefs, time and dialog; it outlives this object.
    //! @param p_runner Makes and runs the methods; it outlives this object.
    //! @param p_role Goals and recipes.
    //! @param p_planner Settings of the planner, without goal.
    // -------------------------------------------------------------------------
    Supervisor(Mission& p_mission,
               MethodRunner& p_runner,
               RoleSpec p_role,
               PlannerSpec p_planner);

    // -------------------------------------------------------------------------
    //! Checks the role before the run: every goal, what is served, every
    //! recipe with every object it may take.
    //! @throws std::runtime_error that names what is wrong.
    // -------------------------------------------------------------------------
    void check();

    //! Back to the start of a run.
    void reset();

    // -------------------------------------------------------------------------
    //! One decision: starts the next goal, runs its method, reacts to its end.
    // -------------------------------------------------------------------------
    void decide();

    // -------------------------------------------------------------------------
    //! @return True when the robot believed it already: asked before the
    //!   beliefs learn it, for @ref learnt.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isKnown(ToldFact const& p_fact) const;

    // -------------------------------------------------------------------------
    //! The beliefs learnt a fact. The goal that waited for it starts again;
    //! so does a plan about the same object, when the fact is new. A recipe
    //! in progress goes on.
    //! @param p_fact What a person told.
    //! @param p_known Value of @ref isKnown before.
    // -------------------------------------------------------------------------
    void learnt(ToldFact const& p_fact, bool p_known);

    //! Adds the counters @c mission.* to a table.
    void measure(Metrics& p_metrics) const;

    //! @return The goals.
    [[nodiscard]] Agenda& getAgenda()
    {
        return m_agenda;
    }

    //! @copydoc getAgenda()
    [[nodiscard]] Agenda const& getAgenda() const
    {
        return m_agenda;
    }

    //! @return Every try since the reset, in order.
    [[nodiscard]] std::vector<Attempt> const& getAttempts() const
    {
        return m_attempts;
    }

private:

    //! Object of each variable of a recipe, as entity ids, without the @c ?.
    using Bindings = std::map<std::string, std::string, std::less<>>;

    //! What drives the robot for the goal in progress.
    enum class Method : std::uint8_t
    {
        None,        //!< Nothing yet.
        Recipe,      //!< A recipe.
        Plan,        //!< The planner.
        Investigate, //!< Nothing moves: is there a question worth asking?
    };

    //! An object to keep in its state, and what the robot tried for it.
    struct Kept
    {
        Literal goal;                     //!< @c (tidy ball).
        Seconds blocked_until{};          //!< Not tried again before.
        std::vector<std::string> asked{}; //!< Questions asked for it.
    };

    //! Tells the agenda which kept goal is false and is the least work.
    void chooseKept();
    //! @return Whether each kept goal holds, in the order of @ref m_kept.
    //!   Computed once per decision, the longest work of a role with many
    //!   objects: a metric read after the move is the one of the decision.
    [[nodiscard]] std::vector<Truth> const& judgeKept() const;
    //! @return What the robot believes, as facts of the domain.
    [[nodiscard]] Knowledge const& getKnowledge() const;
    //! @return Who asks the questions, or null: nobody to ask.
    [[nodiscard]] MissionDialog* findDialog() const;
    //! @return True when a fact may change the plan of a goal: it is about
    //!   one of its objects.
    [[nodiscard]] bool isAbout(AgendaGoal const& p_goal,
                               ToldFact const& p_fact) const;
    //! @return The entry of a goal of the agenda, or null.
    [[nodiscard]] Kept* findKept(AgendaGoal const& p_goal);
    //! Starts the next goal of the agenda.
    void nextGoal();
    //! Starts the next method of the goal in progress, or gives up.
    void nextMethod();
    //! Starts a recipe if it may start now.
    [[nodiscard]] bool startRecipe(Recipe const& p_recipe,
                                   Bindings const& p_bindings);
    //! Starts the planner.
    void startPlan();
    //! The recipe in progress ended, or lasts too long.
    void endRecipe(Status p_status);
    //! The plan in progress ended.
    void endPlan();
    //! No plan: looks for a question worth asking, then gives up.
    void investigate();
    //! Counts the goal in progress and tells how it ended.
    void conclude(PlanFailure p_failure);

    //! @return Every way to give an object to each variable of a literal.
    [[nodiscard]] std::vector<Bindings>
    bindingsOf(Literal const& p_literal,
               std::vector<std::string> const& p_types) const;
    //! Checks a recipe with every object it may take.
    void checkRecipe(Recipe const& p_recipe) const;
    //! Checks the name, the number of arguments and the objects of a literal.
    //! @return Types of its arguments.
    std::vector<std::string> const&
    checkLiteral(Literal const& p_literal, std::string const& p_where) const;
    //! Objects of a recipe for a goal; nothing when it achieves another one.
    [[nodiscard]] std::optional<Bindings> match(Recipe const& p_recipe,
                                                AgendaGoal const& p_goal) const;
    //! A literal with its variables replaced by their objects.
    [[nodiscard]] static Literal bind(Literal p_literal,
                                      Bindings const& p_bindings);
    //! @return True when the beliefs show every literal of a goal; a goal
    //!   written in PDDL cannot be read this way.
    [[nodiscard]] bool isConfirmed(AgendaGoal const& p_goal) const;
    //! What the robot believes of the atom of a ground literal.
    [[nodiscard]] Truth judge(Literal const& p_literal) const;
    //! Writes a new try.
    void
    record(std::string p_method, Attempt::Result p_result, std::string p_why);
    //! Writes the end of the try in progress, if any.
    //! @return True when a try was in progress.
    bool close(Attempt::Result p_result, std::string p_why = {});

    Mission& m_mission;
    MethodRunner& m_runner;
    RoleSpec m_role;
    PlannerSpec m_planner; //!< Without goal.
    Agenda m_agenda;
    Method m_method = Method::None;
    std::size_t m_next_recipe = 0U; //!< Recipes looked at for this goal.
    bool m_exclusive = false;       //!< A recipe forbids the planner.
    bool m_tried = false;           //!< A recipe started for this goal.
    Seconds m_deadline{};           //!< End of the time of the recipe.
    std::vector<Attempt> m_attempts;
    std::uint32_t m_replans = 0U; //!< Of the plans that ended.
    std::uint32_t m_recipes = 0U; //!< Goals reached by a recipe.
    //! Goals said reached that the beliefs do not show.
    std::uint32_t m_unconfirmed = 0U;
    std::vector<Kept> m_kept; //!< @ref RoleSpec::keep, one per object.
    std::vector<Literal> m_kept_goals; //!< Of @ref m_kept, in PDDL names.
    mutable std::vector<Truth> m_kept_values; //!< See @ref judgeKept.
    mutable std::optional<Seconds> m_judged;  //!< Time of @ref m_kept_values.
};

} // namespace robotik
