// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Run.hpp
//! Blocking loops for examples and tests. An application with its own
//! clock can call Mission::update, RoboticCell::step and Mission::afterStep.
//!
//! @par Contract
//! Use a prepared Mission on an active cell, or a Simulation. One call
//! advances one host at a time. The time limit is relative to the cell clock.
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

namespace detail
{
template <typename Host>
Mission& job(Host& p_host)
{
    if constexpr (std::is_same_v<Host, Mission>)
    {
        return p_host;
    }
    else
    {
        return p_host.mission();
    }
}

template <typename Host>
void advanceJob(Host& p_host, Seconds p_dt)
{
    if constexpr (std::is_same_v<Host, Mission>)
    {
        if (stepMission(p_host, p_dt) != RobotRuntime::StepStatus::OK)
        {
            throw std::runtime_error("The cell could not run the mission");
        }
    }
    else
    {
        p_host.step(p_dt);
    }
}

// -----------------------------------------------------------------------------
//! A run has a limit >= 0 and steps of dt > 0, both finite: otherwise the
//! clock never reaches the end and the loop never stops.
inline void checkRun(Seconds p_limit, Seconds p_dt)
{
    if (!(p_limit.value() >= 0.0) || !std::isfinite(p_limit.value()) ||
        !(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument(
            "run: the limit must be >= 0 and dt > 0, both finite");
    }
}

// -----------------------------------------------------------------------------
} // namespace detail

//! Request one skill and wait for its result.
template <typename Host>
SkillState run(Host& p_host,
               SkillId p_skill,
               Seconds p_limit,
               Seconds p_dt = Seconds(0.01))
{
    detail::checkRun(p_limit, p_dt);
    Mission& mission = detail::job(p_host);
    mission.start();
    mission.skills().request(p_skill);
    Seconds const end = mission.cell().time() + p_limit;
    for (;;)
    {
        SkillState const state = mission.skills().state(p_skill);
        bool const over = state == SkillState::Succeeded ||
                          state == SkillState::Failed ||
                          state == SkillState::Cancelled;
        if (over || mission.cell().time() >= end)
        {
            return state;
        }
        detail::advanceJob(p_host, p_dt);
    }
}

//! Submit a goal and cancel it on timeout.
template <typename Host>
Result<void>
run(Host& p_host, Goal p_goal, Seconds p_limit, Seconds p_dt = Seconds(0.01))
{
    detail::checkRun(p_limit, p_dt);
    Mission& mission = detail::job(p_host);
    std::string const text = toString(p_goal);
    ROBOTIK_TRY_LET(goal, mission.submit(std::move(p_goal)));
    auto const isRunning = [&]
    { return !isOver(mission.goalState(goal).value_or(GoalState::Cancelled)); };
    Seconds const end = mission.cell().time() + p_limit;
    while (isRunning() && mission.cell().time() < end)
    {
        detail::advanceJob(p_host, p_dt);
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
            detail::advanceJob(p_host, p_dt);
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
    detail::checkRun(p_limit, p_dt);
    Mission& mission = detail::job(p_host);
    mission.start();
    Seconds const end = mission.cell().time() + p_limit;
    while (mission.status() != Status::SUCCESS &&
           mission.status() != Status::FAILURE && mission.cell().time() < end)
    {
        detail::advanceJob(p_host, p_dt);
    }
    return mission.status();
}

} // namespace robotik
