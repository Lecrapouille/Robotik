// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Escort.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>

namespace reception
{

// -----------------------------------------------------------------------------
EscortSkill::EscortSkill(PlanarBase& p_base,
                         Visit const& p_visit,
                         Settings const& p_settings,
                         bool p_return)
    : m_base(p_base), m_visit(p_visit), m_settings(p_settings), m_return(p_return)
{
}

// -----------------------------------------------------------------------------
void EscortSkill::reset()
{
    m_person.clear();
    m_path = nullptr;
    m_waypoint = 0;
    m_waiting = false;
    m_wait_time = robotik::Seconds(0.0);
    m_unseen_since = robotik::Seconds(-1.0);
}

// -----------------------------------------------------------------------------
//! Capture the visitor once. A later registration must not redirect this trip.
bool EscortSkill::selectRoute()
{
    if (m_return)
    {
        m_path = &m_settings.return_path;
        return true;
    }
    auto const route = m_settings.routes.find(m_visit.room);
    if (m_visit.person.empty() || route == m_settings.routes.end())
    {
        return false;
    }
    m_person = m_visit.person;
    m_path = &route->second;
    return true;
}

// -----------------------------------------------------------------------------
//! SUCCESS means the guide may move. RUNNING holds the base for the visitor.
robotik::Status EscortSkill::checkVisitor(robotik::RobotContext const& p_context,
                                          robotik::Seconds p_dt,
                                          robotik::Vector3& p_visitor)
{
    auto const* person = p_context.beliefs.findPerson(m_person);
    bool const fresh = person && p_context.time >= person->seen &&
                       p_context.time - person->seen <= m_settings.fresh_for;
    if (!fresh)
    {
        // Start the timeout at the first missed observation.
        if (m_unseen_since < robotik::Seconds{})
        {
            m_unseen_since = p_context.time;
        }
        m_wait_time += p_dt;
        m_waiting = p_context.time - m_unseen_since < m_settings.lost_timeout;
        if (!m_waiting)
        {
            return fail("visitor_lost", "the escorted visitor is no longer seen");
        }
        return robotik::Status::RUNNING;
    }

    // Reception stores tracks in the base frame. Compare both positions
    // in the world frame and keep the previous state between the thresholds.
    m_unseen_since = robotik::Seconds(-1.0);
    auto const& pose = p_context.robot.getBase().pose;
    p_visitor = pose * person->position;
    auto const delta = p_visitor - pose.position;
    robotik::Length const gap(std::hypot(delta.x, delta.y));
    if (gap > m_settings.stop_distance)
    {
        m_waiting = true;
    }
    else if (gap <= m_settings.resume_distance)
    {
        m_waiting = false;
    }
    if (m_waiting)
    {
        m_wait_time += p_dt;
        return robotik::Status::RUNNING;
    }
    return robotik::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
//! Skip reached points and cap the last step so it cannot overshoot the next.
bool EscortSkill::followRoute(robotik::Vector3 const& p_position,
                              robotik::Seconds p_dt)
{
    while (m_waypoint < m_path->size())
    {
        auto const delta = (*m_path)[m_waypoint].position - p_position;
        robotik::Length const distance(std::hypot(delta.x, delta.y));
        if (distance <= m_settings.tolerance)
        {
            ++m_waypoint;
            continue;
        }
        robotik::LinearVelocity const speed =
            std::min(m_settings.speed, robotik::LinearVelocity(distance / p_dt));
        m_base.drive(speed * (delta.x / distance.value()),
                     speed * (delta.y / distance.value()));
        return false;
    }
    return true;
}

// -----------------------------------------------------------------------------
robotik::Status EscortSkill::tick(robotik::RobotContext& p_context,
                                  robotik::Seconds p_dt)
{
    // Every early exit leaves a zero command.
    m_base.stop();
    if (!m_path && !selectRoute())
    {
        return fail("no_visit", "no registered visitor with a configured route");
    }
    if (m_path->empty())
    {
        return fail("empty_route", "the configured route is empty");
    }

    // The robot returns to the desk alone.
    robotik::Vector3 visitor{};
    if (!m_return)
    {
        auto const status = checkVisitor(p_context, p_dt, visitor);
        if (status != robotik::Status::SUCCESS)
        {
            return status;
        }
    }
    if (!followRoute(p_context.robot.getBase().pose.position, p_dt))
    {
        return robotik::Status::RUNNING;
    }

    // Wait at the room until the visitor has also arrived.
    if (!m_return)
    {
        auto const delta = m_path->back().position - visitor;
        if (robotik::Length(std::hypot(delta.x, delta.y)) > m_settings.arrival_distance)
        {
            m_waiting = true;
            m_wait_time += p_dt;
            return robotik::Status::RUNNING;
        }
    }
    m_waiting = false;
    return robotik::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
void EscortSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_waiting = false;
    m_base.stop();
}

// -----------------------------------------------------------------------------
bool EscortSkill::isWaiting() const
{
    return m_waiting;
}
// -----------------------------------------------------------------------------
robotik::Seconds EscortSkill::getWaitTime() const
{
    return m_wait_time;
}

// -----------------------------------------------------------------------------
//! Reads a non-empty path of finite points in the world frame.
static robotik::Result<std::vector<robotik::Pose>>
readPath(robotik::ConfigNode const& p_node)
{
    if (!p_node.isSequence() || p_node.items().empty())
    {
        return robotik::failure(
            "escort: a route must contain at least one [x, y, z] point");
    }
    std::vector<robotik::Pose> path;
    for (auto const& point : p_node.items())
    {
        robotik::ConfigNode wrapper;
        wrapper.put("point", point);
        robotik::Vector3 position;
        ROBOTIK_TRY_ASSIGN(position,
                           wrapper.vector3("point", robotik::Vector3::ZERO));
        if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
            !std::isfinite(position.z))
        {
            return robotik::failure("escort: route coordinates must be finite");
        }
        robotik::Pose pose;
        pose.position = position;
        path.push_back(pose);
    }
    return path;
}

// -----------------------------------------------------------------------------
robotik::Result<EscortSkill::Settings>
readEscortSettings(robotik::ConfigNode const& p_node)
{
    if (!p_node.isMap())
    {
        return robotik::failure("escort: expected a map");
    }
    EscortSkill::Settings settings;
    ROBOTIK_TRY(p_node.read("escort",
                            { "routes",
                              "return_path",
                              { "speed", settings.speed },
                              { "stop_distance", settings.stop_distance },
                              { "resume_distance", settings.resume_distance },
                              { "arrival_distance", settings.arrival_distance },
                              { "tolerance", settings.tolerance },
                              { "fresh_for", settings.fresh_for },
                              { "lost_timeout", settings.lost_timeout } }));
    if (!p_node.at("routes").isMap())
    {
        return robotik::failure("escort: routes must be a map");
    }
    for (auto const& [room, route] : p_node.at("routes").entries())
    {
        ROBOTIK_TRY_ASSIGN(settings.routes[room], readPath(route));
    }
    ROBOTIK_TRY_ASSIGN(settings.return_path,
                       readPath(p_node.at("return_path")));
    for (double const value : { settings.speed.value(),
                                settings.stop_distance.value(),
                                settings.resume_distance.value(),
                                settings.arrival_distance.value(),
                                settings.tolerance.value(),
                                settings.fresh_for.value(),
                                settings.lost_timeout.value() })
    {
        if (!std::isfinite(value) || value <= 0.0)
        {
            return robotik::failure("escort: the speed, the distances and the "
                                    "times must be finite and positive");
        }
    }
    if (settings.resume_distance >= settings.stop_distance ||
        settings.tolerance >= settings.arrival_distance)
    {
        return robotik::failure(
            "escort: require resume_distance < stop_distance and tolerance < "
            "arrival_distance");
    }
    return settings;
}

} // namespace reception
