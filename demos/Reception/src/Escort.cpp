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
PlanarBase::PlanarBase(std::string p_name) : Actuator(std::move(p_name)) {}

// -----------------------------------------------------------------------------
robotik::Result<void> PlanarBase::bind(robotik::Robot& p_robot)
{
    m_resources = &p_robot.getResources();
    m_resource = p_robot.getActuators().getResource(*this);
    return {};
}

// -----------------------------------------------------------------------------
void PlanarBase::drive(robotik::LinearVelocity p_x, robotik::LinearVelocity p_y)
{
    m_resources->checkWrite(m_resource, getName());
    m_x = p_x;
    m_y = p_y;
}

// -----------------------------------------------------------------------------
void PlanarBase::disable(robotik::Robot& /*p_robot*/) noexcept
{
    m_x = robotik::LinearVelocity(0.0);
    m_y = robotik::LinearVelocity(0.0);
}

// -----------------------------------------------------------------------------
robotik::LinearVelocity PlanarBase::getX() const
{
    return m_x;
}
// -----------------------------------------------------------------------------
robotik::LinearVelocity PlanarBase::getY() const
{
    return m_y;
}

// -----------------------------------------------------------------------------
PlanarBackend::PlanarBackend(PlanarBase& p_base) : m_base(p_base) {}
// -----------------------------------------------------------------------------
void PlanarBackend::attach(robotik::RobotIo& /*p_robot*/) {}
// -----------------------------------------------------------------------------
void PlanarBackend::reset(robotik::RobotIo& p_robot)
{
    m_base.drive(robotik::LinearVelocity(0.0), robotik::LinearVelocity(0.0));
    auto base = p_robot.getTrueBase();
    base.twist = {};
    p_robot.measureBase(base);
}
// -----------------------------------------------------------------------------
void PlanarBackend::write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept
{
    auto base = p_robot.getTrueBase();
    robotik::Vector3 const velocity(
        m_base.getX().value(), m_base.getY().value(), 0.0);
    base.twist.linear = robotik::withUnit<robotik::LinearVelocity>(velocity);
    base.pose.position += velocity * p_dt.value();
    p_robot.measureBase(base);
    for (robotik::JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        double const target =
            robotik::isPositionMode(p_robot.getMode(id))
                ? p_robot.getTarget(id)
                : p_robot.getPosition(id);
        if (p_robot.isPrismatic(id))
        {
            p_robot.measureJoint(robotik::Prismatic{ id },
                                 robotik::Length(target),
                                 robotik::LinearVelocity(0.0));
        }
        else
        {
            p_robot.measureJoint(robotik::Revolute{ id },
                                 robotik::Radians(target),
                                 robotik::AngularVelocity(0.0));
        }
    }
}

// -----------------------------------------------------------------------------
EscortSkill::EscortSkill(Visit const& p_visit,
                         Settings const& p_settings,
                         bool p_return)
    : m_visit(p_visit), m_settings(p_settings), m_return(p_return)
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
robotik::Status EscortSkill::tick(robotik::RobotContext& p_context,
                                  robotik::Seconds p_dt)
{
    auto* base = p_context.robot.getActuators().findFirst<PlanarBase>();
    if (base == nullptr)
    {
        return fail("no_navigation", "no mobile platform actuator");
    }
    // Stop first: every early exit leaves a zero command.
    base->drive(robotik::LinearVelocity(0.0), robotik::LinearVelocity(0.0));
    if (m_path == nullptr)
    {
        if (m_return)
        {
            m_path = &m_settings.return_path;
        }
        else
        {
            auto route = m_settings.routes.find(m_visit.room);
            if (m_visit.person.empty() || route == m_settings.routes.end())
            {
                return fail("no_visit",
                            "no registered visitor with a configured route");
            }
            m_person = m_visit.person;
            m_path = &route->second;
        }
    }
    if (m_path->empty())
    {
        return fail("empty_route", "the configured route is empty");
    }
    robotik::Vector3 const position = p_context.robot.getBase().pose.position;
    robotik::Vector3 visitor;
    if (!m_return)
    {
        auto const* person = p_context.beliefs.findPerson(m_person);
        bool const fresh =
            person != nullptr && p_context.time >= person->seen &&
            p_context.time - person->seen <= m_settings.fresh_for;
        if (!fresh)
        {
            if (m_unseen_since.value() < 0.0)
            {
                m_unseen_since = p_context.time;
            }
            m_waiting = true;
            m_wait_time += p_dt;
            if (p_context.time - m_unseen_since >= m_settings.lost_timeout)
            {
                m_waiting = false;
                return fail("visitor_lost",
                            "the escorted visitor is no longer seen");
            }
            return robotik::Status::RUNNING;
        }
        m_unseen_since = robotik::Seconds(-1.0);
        // Reception has one robot: person beliefs are in its base frame.
        visitor = p_context.robot.getBase().pose * person->position;
        double const gap =
            std::hypot(visitor.x - position.x, visitor.y - position.y);
        if (gap > m_settings.stop_distance.value())
        {
            m_waiting = true;
        }
        if (gap <= m_settings.resume_distance.value())
        {
            m_waiting = false;
        }
        if (m_waiting)
        {
            m_wait_time += p_dt;
            return robotik::Status::RUNNING;
        }
    }
    while (m_waypoint < m_path->size())
    {
        auto const delta = (*m_path)[m_waypoint].position - position;
        double const distance = std::hypot(delta.x, delta.y);
        if (distance <= m_settings.tolerance.value())
        {
            ++m_waypoint;
            continue;
        }
        double const speed =
            std::min(m_settings.speed.value(), distance / p_dt.value());
        base->drive(robotik::LinearVelocity(speed * delta.x / distance),
                    robotik::LinearVelocity(speed * delta.y / distance));
        return robotik::Status::RUNNING;
    }
    if (!m_return)
    {
        auto const delta = m_path->back().position - visitor;
        if (std::hypot(delta.x, delta.y) > m_settings.arrival_distance.value())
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
void EscortSkill::cancel(robotik::RobotContext& p_context)
{
    m_waiting = false;
    if (auto* base = p_context.robot.getActuators().findFirst<PlanarBase>())
    {
        base->drive(robotik::LinearVelocity(0.0), robotik::LinearVelocity(0.0));
    }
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
    ROBOTIK_TRY(p_node.checkKeys({ "routes",
                                   "return_path",
                                   "speed",
                                   "stop_distance",
                                   "resume_distance",
                                   "arrival_distance",
                                   "tolerance",
                                   "fresh_for",
                                   "lost_timeout" },
                                 "escort"));
    EscortSkill::Settings settings;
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
    auto positive = [&p_node](char const* p_key,
                              double p_default) -> robotik::Result<double>
    {
        double value;
        ROBOTIK_TRY_ASSIGN(value, p_node.number(p_key, p_default));
        if (!std::isfinite(value) || value <= 0.0)
        {
            return robotik::failure(std::string("escort: '") + p_key +
                                    "' must be finite and positive");
        }
        return value;
    };
    double value;
    ROBOTIK_TRY_ASSIGN(value, positive("speed", 0.6));
    settings.speed = robotik::LinearVelocity(value);
    ROBOTIK_TRY_ASSIGN(value, positive("stop_distance", 2.2));
    settings.stop_distance = robotik::Length(value);
    ROBOTIK_TRY_ASSIGN(value, positive("resume_distance", 1.7));
    settings.resume_distance = robotik::Length(value);
    ROBOTIK_TRY_ASSIGN(value, positive("arrival_distance", 1.4));
    settings.arrival_distance = robotik::Length(value);
    ROBOTIK_TRY_ASSIGN(value, positive("tolerance", 0.08));
    settings.tolerance = robotik::Length(value);
    ROBOTIK_TRY_ASSIGN(value, positive("fresh_for", 0.5));
    settings.fresh_for = robotik::Seconds(value);
    ROBOTIK_TRY_ASSIGN(value, positive("lost_timeout", 4.0));
    settings.lost_timeout = robotik::Seconds(value);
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
