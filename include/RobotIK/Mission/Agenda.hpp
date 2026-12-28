// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Agenda.hpp
//! What a robot with a role has to do, and which goal comes next.
//!
//! Plain logic without a planner, a robot or a clock: the mission starts the
//! goals and says how they end.
//!
//! @par Contract
//! - Promises: one goal at a time. The duties come first, then the requests
//!   in the order they came, then what the robot keeps true, then the rest.
//!   A request interrupts the rest, never another goal.
//! - Errors: @ref robotik::Agenda::start without a goal to start throws
//!   @c std::logic_error.
//! - Not real time: it runs at the decisions of the mission, and allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Mission/MissionSpec.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

//! Number of a goal of the agenda, unique for the life of a mission: what
//! @ref Mission::submit gives, to follow the goal or to cancel it. 0: none.
using GoalId = std::uint64_t;

// ****************************************************************************
//! Where a goal of the agenda is.
// ****************************************************************************
enum class GoalState : std::uint8_t
{
    Waiting,   //!< Its turn has not come, or it starts again.
    Running,   //!< The robot acts to reach it.
    Asking,    //!< The robot waits for the answer of a person.
    Reached,   //!< Done.
    Failed,    //!< No method reached it.
    Cancelled, //!< Dropped: cancelled, stop, another request instead.
};

//! @return @c "waiting", @c "running"...
[[nodiscard]] char const* toString(GoalState p_state);

//! @return True for a goal that will not change any more.
[[nodiscard]] constexpr bool isOver(GoalState p_state)
{
    return p_state == GoalState::Reached || p_state == GoalState::Failed ||
           p_state == GoalState::Cancelled;
}

// ****************************************************************************
//! A goal of the agenda, and why the robot has it.
// ****************************************************************************
struct AgendaGoal
{
    //! Why the robot has this goal.
    enum class Origin : std::uint8_t
    {
        Duty,    //!< @ref RoleSpec::goals.
        Request, //!< A person asked for it.
        Keep,    //!< @ref RoleSpec::keep: something is no longer as it must be.
        Rest,    //!< @ref RoleSpec::rest.
    };

    Origin origin = Origin::Request; //!< Why.
    Goal goal{};                     //!< What to reach.
    std::string speaker{};           //!< Who asked; empty for the others.
    //! Questions already asked to reach it: each one is asked once.
    std::vector<std::string> asked{};
    //! Given by the agenda.
    GoalId id = 0U;
};

// ****************************************************************************
//! One try to reach a goal of the agenda: with which recipe, or with the
//! planner, and how it ended. The list of the tries explains a run: why the
//! robot planned although there was a recipe.
//!
//! @code
//! for (robotik::Attempt const& attempt : mission.getDiagnostics().attempts)
//! {
//!     std::cout << attempt.goal << ": " << attempt.method << ' '
//!               << robotik::toString(attempt.result) << '\n';
//! }
//! @endcode
// ****************************************************************************
struct Attempt
{
    //! How a try ended.
    enum class Result : std::uint8_t
    {
        Running, //!< In progress.
        Reached, //!< The goal is true.
        Failed,  //!< It is not; the next method is tried.
        Skipped, //!< A recipe that could not start (@ref Recipe::when).
        Dropped, //!< The goal changed: stop, a new fact, a question.
    };

    std::string goal{};              //!< @c "(in red_cube box)".
    std::string method{};            //!< @c "plan", or the file of the recipe.
    Seconds start{};                 //!< Clock of the mission.
    Seconds end{};                   //!< Same, once it ended.
    Result result = Result::Running; //!< How it ended.
    std::string why{};               //!< Cause of a failure, or empty.
};

//! @return @c "reached", @c "failed"...
[[nodiscard]] char const* toString(Attempt::Result p_result);
//! @return One line for a trace: @c "(in red_cube box) at 0 s: pick.bt.yaml
//!   failed, the sequence failed (3.2 s)".
[[nodiscard]] std::string toString(Attempt const& p_attempt);

// ****************************************************************************
//! The goals of a robot that has a role: its intentions, where @ref Beliefs
//! holds what it knows.
//!
//! Why: with a behavior tree, somebody writes when to serve, when to ask and
//! when to go back. Here the robot has goals of four origins, and this
//! class is the only place that orders them.
//!
//! How: the mission asks @ref hasNext at each decision, starts the goal
//! given by @ref start, and tells @ref end. A goal that waits for the answer
//! of a person is parked: nothing else starts, since the person is there,
//! and @ref resume plans it again with what the robot learnt.
//!
//! Limits: no priority between requests; a request parked blocks the next
//! ones until the answer, or the patience of the role
//! (@ref RoleSpec::patience).
//!
//! @code
//! robotik::Agenda agenda(role);
//! agenda.add({ .goal = { { espresso_on_table1 } }, .speaker = "alice" });
//! while (agenda.hasNext())
//! {
//!     robotik::AgendaGoal const& goal = agenda.start();
//!     agenda.end(reach(goal));
//! }
//! @endcode
// ****************************************************************************
class Agenda
{
public:

    //! Requests waiting at most: a robot does not promise more.
    static constexpr std::size_t MAX_WAITING = 8U;
    //! Goals over whose state is kept, the last ones.
    static constexpr std::size_t MAX_OVER = 100U;

    // -------------------------------------------------------------------------
    //! @param p_role Duties and rest of the robot.
    // -------------------------------------------------------------------------
    explicit Agenda(RoleSpec p_role);

    // -------------------------------------------------------------------------
    //! Adds a request at the end of the queue.
    //! @return Its number; nothing when @ref MAX_WAITING requests wait
    //!   already.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<GoalId> add(AgendaGoal p_goal);

    // -------------------------------------------------------------------------
    //! Drops one goal, in progress or waiting; the others stay. It counts
    //! neither as done nor failed.
    //! @return False when it is over already, or unknown.
    // -------------------------------------------------------------------------
    bool cancel(GoalId p_id);

    // -------------------------------------------------------------------------
    //! @param p_id Number of a goal.
    //! @return Where it is; nothing for a number never given, given before
    //!   the last @ref reset, or too old (@ref MAX_OVER).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<GoalState> getState(GoalId p_id) const;

    // -------------------------------------------------------------------------
    //! Tells what the robot would restore next, or nothing. It replaces the
    //! last one told: the best choice changes while the robot works. No
    //! effect after @ref stop, until the next request.
    // -------------------------------------------------------------------------
    void setKept(std::optional<AgendaGoal> p_goal);

    // -------------------------------------------------------------------------
    //! @return True when a goal must start now: nothing runs and something is
    //!   to do, or the robot rests and somebody asked for something.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasNext() const;

    // -------------------------------------------------------------------------
    //! Takes the next goal; it replaces the rest in progress.
    //! @return The goal to reach, valid until the next call of this class.
    //! @throws std::logic_error when @ref hasNext is false.
    // -------------------------------------------------------------------------
    AgendaGoal const& start();

    // -------------------------------------------------------------------------
    //! The goal in progress ended.
    //! @param p_reached True when it is reached.
    // -------------------------------------------------------------------------
    void end(bool p_reached);

    // -------------------------------------------------------------------------
    //! The goal in progress waits for the answer to a question.
    //! @param p_question Its key, kept in @ref AgendaGoal::asked.
    // -------------------------------------------------------------------------
    void park(std::string p_question);

    // -------------------------------------------------------------------------
    //! The goal in progress is about this object from now on
    //! (@ref robotik::choose).
    //! @param p_variable A variable of the goal, without @c ?.
    //! @param p_object Entity id.
    // -------------------------------------------------------------------------
    void choose(std::string_view p_variable, std::string const& p_object);

    //! What the goal in progress says of now was read: only the end is left
    //! (@ref robotik::endDescription).
    void endDescription();

    // -------------------------------------------------------------------------
    //! The robot learnt something: the goal parked, or in progress, starts
    //! again first. No effect on the rest.
    // -------------------------------------------------------------------------
    void resume();

    // -------------------------------------------------------------------------
    //! Drops the goal in progress and the requests that wait (somebody asks
    //! for something else instead). They count neither as done nor failed.
    // -------------------------------------------------------------------------
    void clear();

    // -------------------------------------------------------------------------
    //! Somebody said stop: as @ref clear, and the robot stays where it is
    //! until the next request.
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Back to the start of a run: the duties, then the rest.
    // -------------------------------------------------------------------------
    void reset();

    //! @return The goal in progress or parked, or null.
    [[nodiscard]] AgendaGoal const* getCurrent() const
    {
        return m_state == State::Idle ? nullptr : &m_current;
    }

    //! @return True while the robot acts to reach a goal.
    [[nodiscard]] bool isRunning() const
    {
        return m_state == State::Running;
    }

    //! @return True while a goal waits for the answer of a person.
    [[nodiscard]] bool isParked() const
    {
        return m_state == State::Parked;
    }

    //! @return True while somebody waits for something: a duty or a request
    //!   runs, is parked or waits. A robot that rests, or tidies by itself,
    //!   is not busy.
    [[nodiscard]] bool isBusy() const;

    //! @return True while the robot works, for a person or by itself: it is
    //!   busy, or it restores something. A robot that rests does not work.
    [[nodiscard]] bool isWorking() const;

    //! @return True when nothing is left to do, the rest included.
    [[nodiscard]] bool isDone() const
    {
        return m_state == State::Idle && !hasNext();
    }

    //! @return True when no request may be added.
    [[nodiscard]] bool isFull() const
    {
        return m_waiting.size() >= MAX_WAITING;
    }

    //! @return Goals that wait for the end of the one in progress.
    [[nodiscard]] std::size_t countWaiting() const
    {
        return m_waiting.size();
    }

    //! @return Duties and requests reached since the reset.
    [[nodiscard]] std::uint32_t countDone() const
    {
        return m_done;
    }

    //! @return Goals not reached since the reset, the rest included.
    [[nodiscard]] std::uint32_t countFailed() const
    {
        return m_failed;
    }

    //! @return Questions asked since the reset.
    [[nodiscard]] std::uint32_t countQuestions() const
    {
        return m_questions;
    }

private:

    //! What becomes of @ref m_current.
    enum class State : std::uint8_t
    {
        Idle,    //!< There is none.
        Running, //!< The robot acts.
        Parked,  //!< It waits for an answer.
    };

    //! Keeps the end of a goal.
    void conclude(AgendaGoal const& p_goal, GoalState p_state);

    RoleSpec m_role;                  //!< Duties and rest.
    std::deque<AgendaGoal> m_waiting; //!< Next goals, in order.
    std::optional<AgendaGoal> m_kept; //!< See @ref setKept.
    AgendaGoal m_current;             //!< In progress or parked.
    State m_state = State::Idle;      //!< Whether @ref m_current holds one.
    bool m_stopped = false;           //!< Somebody said stop.
    bool m_must_rest = false;         //!< The robot moved since its last rest.
    std::uint32_t m_done = 0U;        //!< See @ref countDone.
    std::uint32_t m_failed = 0U;      //!< See @ref countFailed.
    std::uint32_t m_questions = 0U;   //!< See @ref countQuestions.
    GoalId m_last_id = 0U;            //!< Never given twice.
    std::map<GoalId, GoalState> m_over; //!< Goals over, the last ones.
};

} // namespace robotik
