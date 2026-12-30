// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Clock.hpp
//! Gives every part of a mission the same time. It follows the simulation or a
//! clock on the real robot.
//!
//! The decisions of a mission (behavior trees, plans, skills, the story)
//! must all read the same time, or a timeout of a tree and the age of a
//! belief disagree. In a simulation, that time is the simulated one: it moves
//! by the step asked, and a slow computer does not change the run. On a real
//! robot, time moves alone: it is the monotonic clock of the host. A
//! @ref robotik::Clock gives that one time; the code that decides never asks
//! @c std::chrono itself.
//!
//! A clock also gives the hour of the day: a reception robot compares it
//! with the time of a meeting. A simulation starts at the hour the
//! scenario gives (@c clock: @c { time_of_day: "09:40" }); a real robot
//! reads the hour of its computer.
//!
//! @par Contract
//! - Promises: @c now() never goes back between two resets.
//! - Expects: one owner advances a @ref robotik::SimulatedClock (the step loop
//!   of the cell, from the time of its physics); everything else only reads
//!   (@c RoboticCell::time, the behavior trees, the planner, the skills
//!   through @c RobotContext::time).
//! - Promises: @c getTimeOfDay() is in [0, 24 h): it starts again at
//!   midnight.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Os.hpp"
#include "RobotIK/Common/Result.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <ctime>
#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! The time every part of a mission reads.
//!
//! All robots and decisions share one clock. Simulation time therefore behaves
//! the same on slow and fast computers. A hardware run also reads its time from
//! one place.
//!
//! @code
//! robotik::SimulatedClock clock;
//! clock.advance(robotik::Seconds(0.01));
//! robotik::Seconds const t = clock.now();   // 0.01 s
//! @endcode
// ****************************************************************************
class Clock
{
public:

    virtual ~Clock() = default;

    //! One day, the period of @ref getTimeOfDay.
    static constexpr double DAY_S = 86400.0;

    //! @return The time since the start of the episode.
    [[nodiscard]] virtual Seconds now() const noexcept = 0;

    //! @return The hour now, as the time since midnight, in [0, 24 h).
    [[nodiscard]] virtual Seconds getTimeOfDay() const noexcept = 0;

    //! Back to zero, for a new episode.
    virtual void reset() = 0;
};

// ----------------------------------------------------------------------------
//! Reads an hour of a file: "09:40" or "09:40:30".
//! @param p_text Hours (0 to 23), minutes, and seconds if any.
//! @return The time since midnight, or a failure that quotes the text.
// -----------------------------------------------------------------------------
//! Number of steps of a fixed length that fill a duration. Counted once, and
//! not by adding steps: a sum of 0.01 drifts, and a loop does one step too many.
//! @param p_duration Time to pass; none below zero.
//! @param p_dt Length of a step, above zero.
//! @return The nearest whole number of steps; zero for a step that is not
//!   above zero.
// -----------------------------------------------------------------------------
[[nodiscard]] inline std::size_t countSteps(Seconds p_duration, Seconds p_dt)
{
    if (!(p_dt > Seconds{}) || !(p_duration > Seconds{}))
    {
        return 0U;
    }
    return static_cast<std::size_t>(
        std::llround(p_duration.value() / p_dt.value()));
}

// ----------------------------------------------------------------------------
[[nodiscard]] inline Result<Seconds> parseTimeOfDay(std::string_view p_text)
{
    unsigned hours = 0U;
    unsigned minutes = 0U;
    unsigned seconds = 0U;
    char end = '\0';
    std::string const text(p_text);
    int const read = std::sscanf(
        text.c_str(), "%2u:%2u:%2u%c", &hours, &minutes, &seconds, &end);
    bool const shape =
        (read == 2 && text.size() == 5U) || (read == 3 && text.size() == 8U);
    if (!shape || hours > 23U || minutes > 59U || seconds > 59U)
    {
        return failure("'" + text + "' is no hour: write HH:MM or HH:MM:SS");
    }
    return Seconds(hours * 3600.0 + minutes * 60.0 + seconds);
}

// ----------------------------------------------------------------------------
//! Writes an hour for a person: "09:40", or "09:40:30" with seconds.
//! @param p_time A time since midnight; taken modulo one day.
// ----------------------------------------------------------------------------
[[nodiscard]] inline std::string formatTimeOfDay(Seconds p_time)
{
    double const day = Clock::DAY_S;
    auto const total = static_cast<long>(
        std::fmod(std::fmod(std::round(p_time.value()), day) + day, day));
    // Large enough for any long: the compiler cannot see that total is
    // less than a day.
    char text[64];
    long const seconds = total % 60L;
    if (seconds == 0L)
    {
        std::snprintf(text,
                      sizeof(text),
                      "%02ld:%02ld",
                      total / 3600L,
                      total / 60L % 60L);
    }
    else
    {
        std::snprintf(text,
                      sizeof(text),
                      "%02ld:%02ld:%02ld",
                      total / 3600L,
                      total / 60L % 60L,
                      seconds);
    }
    return text;
}

// ****************************************************************************
//! Simulated time: it moves only when the mission steps.
//!
//! MuJoCo may divide the requested @c dt into smaller steps. @ref set copies
//! its resulting time exactly, so the mission clock stays aligned with the
//! physics.
//!
//! @code
//! robotik::SimulatedClock clock;
//! clock.advance(robotik::Seconds(0.01));   // one step
//! clock.reset();                           // a new episode: 0 s
//! @endcode
// ****************************************************************************
class SimulatedClock final: public Clock
{
public:

    //! @return The simulated time since the last @ref reset.
    [[nodiscard]] Seconds now() const noexcept override
    {
        return m_now;
    }

    //! @return The hour of the start (@ref setStartOfDay) plus the
    //!   simulated time, in [0, 24 h).
    [[nodiscard]] Seconds getTimeOfDay() const noexcept override
    {
        return Seconds(std::fmod((m_start_of_day + m_now).value(), DAY_S));
    }

    // -------------------------------------------------------------------------
    //! Moves the time by one step.
    //! @param p_dt Duration of the step (positive).
    // -------------------------------------------------------------------------
    void advance(Seconds p_dt)
    {
        m_now = m_now + p_dt;
    }

    // -------------------------------------------------------------------------
    //! Takes the time given by the physics (it must not go back).
    //! @param p_now Time of the physics since the reset.
    // -------------------------------------------------------------------------
    void set(Seconds p_now)
    {
        m_now = p_now;
    }

    //! Back to zero, for a new episode.
    void reset() override
    {
        m_now = Seconds{};
    }

    // -------------------------------------------------------------------------
    //! Gives the hour at the start of each episode (midnight by default).
    //! @param p_time Time since midnight, e.g. @c parseTimeOfDay("09:40").
    // -------------------------------------------------------------------------
    void setStartOfDay(Seconds p_time)
    {
        m_start_of_day =
            Seconds(std::fmod(std::fmod(p_time.value(), DAY_S) + DAY_S, DAY_S));
    }

private:

    //! Time since the last reset.
    Seconds m_now{};
    //! The hour at the start of the episode.
    Seconds m_start_of_day{};
};

// ****************************************************************************
//! Real elapsed time from the computer clock. This clock never moves backwards.
//!
//! It never jumps when the date of the computer changes
//! (@c std::chrono::steady_clock).
//!
//! @code
//! robotik::SteadyClock clock;            // starts at 0 s now
//! robotik::Seconds const t = clock.now();
//! @endcode
// ****************************************************************************
class SteadyClock final: public Clock
{
public:

    SteadyClock() : m_start(std::chrono::steady_clock::now()) {}

    //! @return Time since the construction or the last @ref reset.
    [[nodiscard]] Seconds now() const noexcept override
    {
        std::chrono::duration<double> const elapsed =
            std::chrono::steady_clock::now() - m_start;
        return Seconds(elapsed.count());
    }

    //! @return The hour of the computer (its time zone), in [0, 24 h).
    [[nodiscard]] Seconds getTimeOfDay() const noexcept override
    {
        std::time_t const now = std::chrono::system_clock::to_time_t(
            std::chrono::system_clock::now());
        std::tm const local = os::getLocalTime(now);
        return Seconds(local.tm_hour * 3600.0 + local.tm_min * 60.0 +
                       local.tm_sec);
    }

    //! Starts again from zero.
    void reset() override
    {
        m_start = std::chrono::steady_clock::now();
    }

private:

    //! Wall time of the start of the episode.
    std::chrono::steady_clock::time_point m_start;
};

} // namespace robotik
