// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Run.hpp
//! Makes the time of a mission pass: one period (@ref stepMission), or a loop
//! until a skill, a goal or the whole job ends (@ref run). A control loop
//! that puts its own work between the parts calls @ref Mission::update,
//! @ref RoboticCell::step and @ref Mission::afterStep itself.
//!
//! @par Contract
//! Use a prepared Mission on an active cell, or a Simulation. One call
//! advances one host at a time. The time limit is relative to the cell clock.
//! A loop throws @c std::runtime_error when the cell cannot run, or when its
//! clock is stopped (@ref RunClock::MAX_STILL_STEPS steps): it never waits
//! forever.
//!
//! Which call makes the time pass depends on what the program holds:
//! | The program holds | One period | Until the end |
//! |-------------------|------------|---------------|
//! | a @ref RoboticCell: motors and sensors, no decision | @c cell.step(dt) | its own loop |
//! | a @ref Mission on a cell: a robot at work | @ref stepMission | @c run(mission, ...) |
//! | a @c Simulation: a world, a story, a verdict | @c simulation.step(dt) | @c run(simulation, ...), @c simulation.run(limit) |
// ****************************************************************************

#pragma once

#include "RobotIK/Mission/Mission.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace robotik
{

//! Run one hardware cycle. The caller retains the driver status.
inline RobotRuntime::StepStatus stepMission(Mission& p_mission, Seconds p_dt)
{
    p_mission.update(p_dt);
    auto const result = p_mission.cell().step(p_dt);
    if (result == RobotRuntime::StepStatus::OK ||
        result == RobotRuntime::StepStatus::UNHEALTHY)
    {
        p_mission.afterStep();
    }
    return result;
}

// ****************************************************************************
//! The time of a blocking loop, read on the clock of the cell.
//!
//! Why: such a loop ends when the clock reaches its limit. A clock that does
//! not move (a driver that repeats its last stamp, a plugin that owns the
//! clock and waits) would hold it forever, and one that goes back to zero (a
//! new episode) would give it the whole limit again.
// ****************************************************************************
class RunClock
{
public:

    //! Steps in a row without a move of the clock before a loop gives up.
    static constexpr std::size_t MAX_STILL_STEPS = 1000U;

    //! @param p_now The time of the cell at the start of the loop.
    explicit RunClock(Seconds p_now) : m_last(p_now) {}

    //! Reads the clock after a step.
    void read(Seconds p_now)
    {
        // A clock behind the last time was reset: it counts from zero.
        m_elapsed = m_elapsed + (p_now >= m_last ? p_now - m_last : p_now);
        m_still = p_now == m_last ? m_still + 1U : 0U;
        m_last = p_now;
    }

    //! @return The time since the start of the loop.
    [[nodiscard]] Seconds elapsed() const
    {
        return m_elapsed;
    }

    //! @return True when waiting longer is useless: the clock is stopped.
    [[nodiscard]] bool isStopped() const
    {
        return m_still >= MAX_STILL_STEPS;
    }

private:

    Seconds m_last;
    Seconds m_elapsed{};
    std::size_t m_still = 0U;
};

namespace detail
{

//! What the loops below share: the mission of the host, one step of the host,
//! and the limit.
template <typename Host>
class Loop
{
public:

    Loop(Host& p_host, Seconds p_limit, Seconds p_dt)
        : m_host(p_host),
          m_limit(p_limit),
          m_dt(p_dt),
          m_clock(mission().cell().time())
    {
        if (!(p_limit.value() >= 0.0) || !std::isfinite(p_limit.value()) ||
            !(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
        {
            throw std::invalid_argument(
                "run: the limit must be >= 0 and dt > 0, both finite");
        }
    }

    [[nodiscard]] Mission& mission()
    {
        if constexpr (std::is_same_v<Host, Mission>)
        {
            return m_host;
        }
        else
        {
            return m_host.mission();
        }
    }

    [[nodiscard]] bool isInTime() const
    {
        return m_clock.elapsed() < m_limit;
    }

    void step()
    {
        if constexpr (std::is_same_v<Host, Mission>)
        {
            if (stepMission(m_host, m_dt) != RobotRuntime::StepStatus::OK)
            {
                throw std::runtime_error("The cell could not run the mission");
            }
        }
        else
        {
            m_host.step(m_dt);
        }
        m_clock.read(mission().cell().time());
        if (m_clock.isStopped())
        {
            throw std::runtime_error("run: the clock of the cell is stopped");
        }
    }

private:

    Host& m_host;
    Seconds m_limit;
    Seconds m_dt;
    RunClock m_clock;
};

} // namespace detail

//! Request one skill and wait for its result.
template <typename Host>
SkillState run(Host& p_host,
               SkillId p_skill,
               Seconds p_limit,
               Seconds p_dt = Seconds(0.01))
{
    detail::Loop<Host> loop(p_host, p_limit, p_dt);
    Mission& mission = loop.mission();
    mission.start();
    mission.skills().request(p_skill);
    for (;;)
    {
        SkillState const state = mission.skills().state(p_skill);
        bool const over = state == SkillState::Succeeded ||
                          state == SkillState::Failed ||
                          state == SkillState::Cancelled;
        if (over || !loop.isInTime())
        {
            return state;
        }
        loop.step();
    }
}

//! Submit a goal and cancel it on timeout.
template <typename Host>
Result<void>
run(Host& p_host, Goal p_goal, Seconds p_limit, Seconds p_dt = Seconds(0.01))
{
    detail::Loop<Host> loop(p_host, p_limit, p_dt);
    Mission& mission = loop.mission();
    std::string const text = toString(p_goal);
    ROBOTIK_TRY_LET(goal, mission.submit(std::move(p_goal)));
    auto const isRunning = [&]
    { return !isOver(mission.goalState(goal).value_or(GoalState::Cancelled)); };
    while (isRunning() && loop.isInTime())
    {
        loop.step();
    }
    if (mission.goalState(goal) == GoalState::Reached)
    {
        return success();
    }
    if (isRunning())
    {
        mission.cancel(goal);
        // What stops now, not what others cancel meanwhile. An operator who
        // holds the robot holds the skills too: they end when he is done.
        std::vector<RunId> runs = mission.skills().stopping();
        while (!runs.empty() && !mission.suspended())
        {
            loop.step();
            std::vector<RunId> const left = mission.skills().stopping();
            std::erase_if(
                runs,
                [&left](RunId const& p_run)
                { return std::ranges::find(left, p_run) == left.end(); });
        }
        std::ostringstream message;
        message << text << ": not reached in " << p_limit.value() << " s";
        return failure(message.str());
    }
    auto const attempts = mission.diagnostics().attempts;
    return failure(text + ": " +
                   (attempts.empty() ? "cancelled" : attempts.back().why));
}

//! Parse and run one goal.
template <typename Host>
Result<void> run(Host& p_host,
                 std::string_view p_goal,
                 Seconds p_limit,
                 Seconds p_dt = Seconds(0.01))
{
    ROBOTIK_TRY_LET(goal, parseGoal(p_goal));
    return run(p_host, std::move(goal), p_limit, p_dt);
}

//! Wait for the mission controller to finish.
template <typename Host>
Status run(Host& p_host, Seconds p_limit, Seconds p_dt = Seconds(0.01))
{
    detail::Loop<Host> loop(p_host, p_limit, p_dt);
    Mission& mission = loop.mission();
    mission.start();
    while (mission.status() != Status::SUCCESS &&
           mission.status() != Status::FAILURE && loop.isInTime())
    {
        loop.step();
    }
    return mission.status();
}

} // namespace robotik
