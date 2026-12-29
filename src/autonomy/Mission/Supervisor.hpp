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
//! - Expects: @ref robotik::Supervisor::prepare once the skills, the
//!   observers and the bindings are there.
//! - Errors: a role that cannot run is a @c std::runtime_error of
//!   @ref robotik::Supervisor::prepare, never a surprise during the run.
//! - Not real time: it runs at the decisions of the mission, and allocates.
// ****************************************************************************

#pragma once

#include "Inquiry.hpp"
#include "RoleCheck.hpp"

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Mission/Agenda.hpp"

#include <cstdint>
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
    // -------------------------------------------------------------------------
    Supervisor(Mission& p_mission, MethodRunner& p_runner);

    // -------------------------------------------------------------------------
    //! Checks the role before the run (@ref checkRole), once the planner is
    //! made.
    //! @throws std::runtime_error that names what is wrong.
    // -------------------------------------------------------------------------
    void prepare();

    //! Back to the start of a run.
    void reset();

    // -------------------------------------------------------------------------
    //! One decision: starts the next goal, runs its method, reacts to its end.
    //! @return @c RUNNING while there is something to do or somebody to serve;
    //!   else how the goals ended.
    // -------------------------------------------------------------------------
    Status decide();

    // -------------------------------------------------------------------------
    //! Drops every goal and the method in progress, now: a decision may be far
    //! away, and the skills move at each step. They end as they must
    //! (@ref Skill::stopping).
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Drops one goal, and its method now when it is in progress.
    //! @return False when it is over already, or unknown.
    // -------------------------------------------------------------------------
    bool cancel(GoalId p_goal);

    // -------------------------------------------------------------------------
    //! The answer to "which one?": the goal that waits takes this object.
    //! @param p_object One of the objects asked about; empty: any of them.
    //! @return False when no goal waits for it, or for another object.
    // -------------------------------------------------------------------------
    bool choose(std::string_view p_object);

    //! Drops every goal and the method in progress, now. The robot goes on with
    //! what it keeps, and rests.
    void cancel();

    //! The goals that failed until now do not count in the end of the next
    //! ones (@ref decide): a program gives another goal after a failure.
    void forgetFailures()
    {
        m_forgotten = m_agenda.countFailed();
    }

    // -------------------------------------------------------------------------
    //! Gives up the goal that waits for an answer when none will come: the
    //! person talked about something else, or the patience of the role is over.
    //! Call it after the dialog heard the persons.
    // -------------------------------------------------------------------------
    void watchQuestion();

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

    //! What drives the robot for the goal in progress.
    enum class Method : std::uint8_t
    {
        None,        //!< Nothing yet.
        Recipe,      //!< A recipe.
        Look,        //!< The planner, to see an object of the goal.
        Plan,        //!< The planner.
        Investigate, //!< Nothing moves: is there a question worth asking?
    };

    //! An object to keep in its state, and what the robot tried for it.
    struct Kept
    {
        Seconds blocked_until{};          //!< Not tried again before.
        std::vector<std::string> asked{}; //!< Questions asked for it.
    };

    //! Works on the goal in progress.
    void work();
    //! Tells the agenda which kept goal is false and is the least work.
    void chooseKept();
    //! @return Whether each kept goal holds, in the order of @ref m_keep.
    //!   Computed once per decision, the longest work of a role with many
    //!   objects: a metric read after the move is the one of the decision.
    [[nodiscard]] std::vector<Truth> const& judgeKept() const;
    //! @return What the robot believes of a literal now.
    [[nodiscard]] Truth judge(Literal const& p_literal) const;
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
    //! Finds the objects of the goal in progress, then starts a method.
    void begin();
    //! Starts the next method of the goal in progress, or gives up.
    void nextMethod();
    //! Starts a recipe if it may start now.
    [[nodiscard]] bool startRecipe(Recipe const& p_recipe,
                                   Bindings const& p_bindings);
    //! The recipe in progress ended, or lasts too long.
    void endRecipe(Status p_status);
    //! The plan in progress ended.
    void endPlan();
    //! No plan: looks for a question worth asking, then gives up.
    void investigate();
    //! Finds the objects that the goal in progress describes
    //! (@ref resolve), and acts when the beliefs do not tell: looks first,
    //! then asks a person, then gives up.
    //! @return False when the goal ends or waits.
    bool chooseObjects();
    //! Starts to look for the first of these facts that has a goal to see it
    //! (@ref PlanningDomain::look), not tried yet.
    //! @return False when there is none.
    bool look(std::vector<Atom> const& p_missing);
    //! The robot looked, or could not: reads the description again.
    void endLook();
    //! Asks a person which of these objects the goal is about.
    //! @param p_sure False when the robot does not know whether they fit.
    void askWhich(Parameter const& p_variable,
                  std::vector<std::string> p_objects,
                  bool p_sure);
    //! Ends the goal in progress, whose objects are not found.
    void failToChoose(PlanFailure p_failure, std::string p_why);
    //! Ends the method of a goal that nobody wants any more.
    void drop();
    //! Counts the goal in progress and tells how it ended.
    void conclude(PlanFailure p_failure);
    //! Objects of a recipe for a goal; nothing when it achieves another one.
    [[nodiscard]] std::optional<Bindings> match(Recipe const& p_recipe,
                                                Goal const& p_goal) const;
    //! @return True when the beliefs show every literal of a goal; a goal
    //!   written in PDDL cannot be read this way.
    [[nodiscard]] bool isConfirmed(Goal const& p_goal) const;
    //! Writes a new try.
    void
    record(std::string p_method, Attempt::Result p_result, std::string p_why);
    //! Writes the end of the try in progress, if any.
    //! @return True when a try was in progress.
    bool close(Attempt::Result p_result, std::string p_why = {});

    Mission& m_mission;
    MethodRunner& m_runner;
    RoleSpec m_role; //!< Its goals are completed by @ref prepare.
    Agenda m_agenda;
    std::optional<Inquiry> m_inquiry; //!< Made by @ref prepare.
    Method m_method = Method::None;
    std::size_t m_next_recipe = 0U; //!< Recipes looked at for this goal.
    bool m_exclusive = false;       //!< A recipe forbids the planner.
    bool m_tried = false;           //!< A recipe started for this goal.
    Seconds m_deadline{};           //!< End of the time of the recipe.
    GoalId m_asked_for = 0U;        //!< Goal that needs an answer, or 0.
    Seconds m_asked_at{};           //!< When the robot asked for it.
    //! The variable that @ref m_asked_for waits for, and what it may be.
    std::string m_variable;
    std::vector<std::string> m_candidates;
    bool m_unsure = false; //!< The robot does not know whether they fit.
    std::string m_looking; //!< The goal of @ref Method::Look.
    std::vector<Attempt> m_attempts;
    std::uint32_t m_forgotten = 0U; //!< See @ref forgetFailures.
    std::uint32_t m_replans = 0U;   //!< Of the plans that ended.
    std::uint32_t m_recipes = 0U;   //!< Goals reached by a recipe.
    //! Goals said reached that the beliefs do not show.
    std::uint32_t m_unconfirmed = 0U;
    std::vector<Literal> m_keep; //!< @ref RoleSpec::keep, one per object.
    std::vector<Kept> m_kept;    //!< The same, in the same order.
    mutable std::vector<Truth> m_kept_values; //!< See @ref judgeKept.
    mutable std::optional<Seconds> m_judged;  //!< Time of @ref m_kept_values.
};

} // namespace robotik
