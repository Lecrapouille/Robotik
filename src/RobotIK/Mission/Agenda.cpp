// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Agenda.hpp"

#include <sstream>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
char const* toString(Attempt::Result p_result)
{
    switch (p_result)
    {
        case Attempt::Result::Running:
            return "running";
        case Attempt::Result::Reached:
            return "reached";
        case Attempt::Result::Failed:
            return "failed";
        case Attempt::Result::Skipped:
            return "skipped";
        case Attempt::Result::Dropped:
            return "dropped";
    }
    return "?";
}

// -----------------------------------------------------------------------------
std::string toString(Attempt const& p_attempt)
{
    std::ostringstream text;
    text << p_attempt.goal << " at " << p_attempt.start << ": "
         << p_attempt.method << ' ' << toString(p_attempt.result);
    if (!p_attempt.why.empty())
    {
        text << ", " << p_attempt.why;
    }
    if (p_attempt.end > p_attempt.start)
    {
        text << " (" << p_attempt.end - p_attempt.start << ')';
    }
    return text.str();
}

// -----------------------------------------------------------------------------
Agenda::Agenda(RoleSpec p_role) : m_role(std::move(p_role))
{
    reset();
}

// -----------------------------------------------------------------------------
void Agenda::reset()
{
    m_waiting.clear();
    m_kept.reset();
    m_stopped = false;
    m_state = State::Idle;
    m_done = 0U;
    m_failed = 0U;
    m_questions = 0U;
    m_must_rest = !m_role.rest.empty();
    if (!m_role.goals.empty())
    {
        m_waiting.push_back(
            { .origin = AgendaGoal::Origin::Duty, .goal = m_role.goals });
    }
}

// -----------------------------------------------------------------------------
bool Agenda::add(AgendaGoal p_goal)
{
    if (m_waiting.size() >= MAX_WAITING)
    {
        return false;
    }
    m_waiting.push_back(std::move(p_goal));
    m_stopped = false;
    return true;
}

// -----------------------------------------------------------------------------
void Agenda::setKept(std::optional<AgendaGoal> p_goal)
{
    m_kept = m_stopped ? std::nullopt : std::move(p_goal);
}

// -----------------------------------------------------------------------------
bool Agenda::hasNext() const
{
    switch (m_state)
    {
        case State::Idle:
            return !m_waiting.empty() || m_kept || m_must_rest;
        case State::Running:
            return m_current.origin == AgendaGoal::Origin::Rest &&
                   (!m_waiting.empty() || m_kept);
        case State::Parked:
            return false;
    }
    return false;
}

// -----------------------------------------------------------------------------
AgendaGoal const& Agenda::start()
{
    if (!hasNext())
    {
        throw std::logic_error("Agenda::start: no goal to start");
    }
    if (m_waiting.empty() && !m_kept)
    {
        m_current = { .origin = AgendaGoal::Origin::Rest, .goal = m_role.rest };
    }
    else
    {
        if (m_waiting.empty())
        {
            m_current = std::move(*m_kept);
            m_kept.reset();
        }
        else
        {
            m_current = std::move(m_waiting.front());
            m_waiting.pop_front();
        }
        // The robot leaves its place: it goes back once all is done.
        m_must_rest = !m_role.rest.empty();
    }
    m_state = State::Running;
    return m_current;
}

// -----------------------------------------------------------------------------
void Agenda::end(bool p_reached)
{
    if (m_state == State::Idle)
    {
        return;
    }
    m_state = State::Idle;
    bool const rest = m_current.origin == AgendaGoal::Origin::Rest;
    if (rest)
    {
        // Tried once: a robot that cannot go back does not try for ever.
        m_must_rest = false;
    }
    if (!p_reached)
    {
        ++m_failed;
    }
    else if (!rest)
    {
        ++m_done;
    }
}

// -----------------------------------------------------------------------------
void Agenda::park(std::string p_question)
{
    if (m_state == State::Running)
    {
        m_current.asked.push_back(std::move(p_question));
        m_state = State::Parked;
        ++m_questions;
    }
}

// -----------------------------------------------------------------------------
void Agenda::resume()
{
    if (m_state != State::Idle && m_current.origin != AgendaGoal::Origin::Rest)
    {
        m_waiting.push_front(std::move(m_current));
        m_state = State::Idle;
    }
}

// -----------------------------------------------------------------------------
void Agenda::clear()
{
    m_waiting.clear();
    m_kept.reset();
    m_state = State::Idle;
}

// -----------------------------------------------------------------------------
void Agenda::stop()
{
    clear();
    m_stopped = true;
    m_must_rest = false;
}

// -----------------------------------------------------------------------------
bool Agenda::isBusy() const
{
    bool const asked = m_current.origin == AgendaGoal::Origin::Duty ||
                       m_current.origin == AgendaGoal::Origin::Request;
    return !m_waiting.empty() || m_state == State::Parked ||
           (m_state == State::Running && asked);
}

// -----------------------------------------------------------------------------
bool Agenda::isWorking() const
{
    return isBusy() || m_kept ||
           (m_state == State::Running &&
            m_current.origin == AgendaGoal::Origin::Keep);
}

} // namespace robotik
