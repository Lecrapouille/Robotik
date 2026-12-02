// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Clock.hpp
/// Gives every part of a mission the same time. It follows the simulation or a
/// clock on the real robot.
///
/// The decisions of a mission (behavior trees, plans, skills, the story)
/// must all read the same time, or a timeout of a tree and the age of a
/// belief disagree. In a simulation, that time is the simulated one: it moves
/// by the step asked, and a slow computer does not change the run. On a real
/// robot, time moves alone: it is the monotonic clock of the host. A
/// @ref robotik::Clock gives that one time; the code that decides never asks
/// @c std::chrono itself.
///
/// @par Contract
/// - Promises: @c now() never goes back between two resets.
/// - Expects: one owner advances a @ref robotik::SimulatedClock (the step loop
///   of the cell, from the time of its physics); everything else only reads
///   (@c RoboticCell::time, the behavior trees, the planner, the skills
///   through @c RobotContext::time).
#pragma once

#include "RobotIK/Common/Math.hpp"

#include <chrono>

namespace robotik
{

// ****************************************************************************
/// The time every part of a mission reads.
///
/// All robots and decisions share one clock. Simulation time therefore behaves
/// the same on slow and fast computers. A hardware run also reads its time from
/// one place.
///
/// @code
/// robotik::SimulatedClock clock;
/// clock.advance(robotik::Seconds(0.01));
/// robotik::Seconds const t = clock.now();   // 0.01 s
/// @endcode
// ****************************************************************************
class Clock
{
public:

    virtual ~Clock() = default;

    /// @return The time since the start of the episode.
    [[nodiscard]] virtual Seconds now() const = 0;

    /// Back to zero, for a new episode.
    virtual void reset() = 0;
};

// ****************************************************************************
/// Simulated time: it moves only when the mission steps.
///
/// MuJoCo may divide the requested @c dt into smaller steps. @ref set copies
/// its resulting time exactly, so the mission clock stays aligned with the
/// physics.
///
/// @code
/// robotik::SimulatedClock clock;
/// clock.advance(robotik::Seconds(0.01));   // one step
/// clock.reset();                           // a new episode: 0 s
/// @endcode
// ****************************************************************************
class SimulatedClock final: public Clock
{
public:

    /// @return The simulated time since the last @ref reset.
    [[nodiscard]] Seconds now() const override
    {
        return m_now;
    }

    // -------------------------------------------------------------------------
    /// Moves the time by one step.
    /// @param p_dt Duration of the step (positive).
    // -------------------------------------------------------------------------
    void advance(Seconds p_dt)
    {
        m_now = m_now + p_dt;
    }

    // -------------------------------------------------------------------------
    /// Takes the time given by the physics (it must not go back).
    /// @param p_now Time of the physics since the reset.
    // -------------------------------------------------------------------------
    void set(Seconds p_now)
    {
        m_now = p_now;
    }

    /// Back to zero, for a new episode.
    void reset() override
    {
        m_now = Seconds{};
    }

private:

    /// Time since the last reset.
    Seconds m_now{};
};

// ****************************************************************************
/// Real elapsed time from the computer clock. This clock never moves backwards.
///
/// It never jumps when the date of the computer changes
/// (@c std::chrono::steady_clock).
///
/// @code
/// robotik::SteadyClock clock;            // starts at 0 s now
/// robotik::Seconds const t = clock.now();
/// @endcode
// ****************************************************************************
class SteadyClock final: public Clock
{
public:

    SteadyClock() : m_start(std::chrono::steady_clock::now()) {}

    /// @return Time since the construction or the last @ref reset.
    [[nodiscard]] Seconds now() const override
    {
        std::chrono::duration<double> const elapsed =
            std::chrono::steady_clock::now() - m_start;
        return Seconds(elapsed.count());
    }

    /// Starts again from zero.
    void reset() override
    {
        m_start = std::chrono::steady_clock::now();
    }

private:

    /// Wall time of the start of the episode.
    std::chrono::steady_clock::time_point m_start;
};

} // namespace robotik
