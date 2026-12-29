// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidySkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>
#include <vector>

using robotik::Status;
using robotik::Vector3;

//! Speed of the base (m/s), and how it slows down near its goal (1/s).
#define SPEED 0.6
#define GAIN 2.0
//! The base is there closer than this (m).
#define ARRIVED 0.015
//! The base faces the object closer than this (rad), and turns at most this
//! fast (rad/s).
#define FACING 0.02
#define TURN 1.2
//! The base keeps its centre this far from the other objects (m): half its
//! diagonal, and a margin.
#define KEEP_AWAY 0.48
//! Side speed that takes the base around an object (m/s).
#define AROUND 0.35
//! Distance on the floor between the centre of the base and the edge of the
//! object it works on (m): the arm reaches it, the base does not touch it.
#define STANDOFF 0.45
//! Places around an object where the base may stop.
#define PLACES 24
//! A trip that lasts longer is lost (s).
#define TRIP_TIMEOUT 25.0

namespace tidy_room
{

// -----------------------------------------------------------------------------
//! Distance on the floor.
static double flat(Vector3 const& p_a, Vector3 const& p_b)
{
    return std::hypot(p_a.x - p_b.x, p_a.y - p_b.y);
}

// -----------------------------------------------------------------------------
//! The objects on the way: all but the one of the trip and the one held.
static void collectObstacles(robotik::RobotContext const& p_context,
                             std::string const& p_object,
                             std::vector<Vector3>& p_obstacles)
{
    p_obstacles.clear();
    for (robotik::WorldObject const& other : p_context.beliefs.objects())
    {
        bool const held = std::ranges::any_of(
            p_context.team,
            [&other](robotik::Robot const* p_robot)
            { return robotik::heldObject(*p_robot) == other.name; });
        if (other.name != p_object && !held)
        {
            p_obstacles.push_back(other.position);
        }
    }
}

// -----------------------------------------------------------------------------
GoToSkill::GoToSkill(robotik::MobileBase& p_drive, std::string p_object)
    : m_drive(p_drive), m_object(std::move(p_object))
{
}

// -----------------------------------------------------------------------------
void GoToSkill::reset()
{
    m_goal.reset();
    m_elapsed = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
Status GoToSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    robotik::WorldObject const* object = p_context.beliefs.find(m_object);
    if (object == nullptr)
    {
        m_drive.stop();
        return fail("unknown_object", m_object + " is not in the beliefs");
    }
    robotik::Pose const pose = p_context.robot.getBase().pose;
    // The target stays fixed during this trip. Other toys can move.
    collectObstacles(p_context, m_object, m_obstacles);
    if (!m_goal)
    {
        // The nearest place around the object with room for the base.
        double const away =
            STANDOFF + 0.5 * std::max(object->size.x, object->size.y);
        for (int i = 0; i < PLACES; ++i)
        {
            double const angle = 2.0 * std::numbers::pi * i / PLACES;
            Vector3 const place(object->position.x + away * std::cos(angle),
                                object->position.y + away * std::sin(angle),
                                pose.position.z);
            bool const room = std::ranges::none_of(
                m_obstacles,
                [&place](Vector3 const& p_other)
                { return flat(place, p_other) < KEEP_AWAY; });
            if (room && (!m_goal || flat(place, pose.position) <
                                        flat(*m_goal, pose.position)))
            {
                m_goal = place;
            }
        }
        if (!m_goal)
        {
            m_drive.stop();
            return fail("no_room", "no free place around " + m_object);
        }
    }

    m_elapsed += p_dt;
    double const left = flat(*m_goal, pose.position);
    // The base faces the object: the arm works in front of it.
    double const face = std::atan2(object->position.y - m_goal->y,
                                   object->position.x - m_goal->x);
    robotik::Radians const yaw = robotik::yaw(pose.rotation);
    double const turn =
        std::remainder(face - yaw.value(), 2.0 * std::numbers::pi);
    if (left < ARRIVED && std::abs(turn) < FACING)
    {
        m_drive.stop();
        return Status::SUCCESS;
    }
    if (m_elapsed.value() > TRIP_TIMEOUT)
    {
        m_drive.stop();
        return fail("no_way", "the base does not reach " + m_object);
    }

    // Straight to the goal, slower at the end; around what is on the way.
    double const speed = std::min(SPEED, GAIN * left);
    double const heading =
        std::atan2(m_goal->y - pose.position.y, m_goal->x - pose.position.x);
    double vx = speed * std::cos(heading);
    double vy = speed * std::sin(heading);
    for (Vector3 const& other : m_obstacles)
    {
        double const apart = flat(pose.position, other);
        // No outward normal exists at the centre of an obstacle.
        if (apart == 0.0)
        {
            m_drive.stop();
            return fail("no_way", "obstacle at the centre of the base");
        }
        double const nx = (pose.position.x - other.x) / apart;
        double const ny = (pose.position.y - other.y) / apart;
        double const inward = vx * nx + vy * ny;
        if (apart > KEEP_AWAY || inward >= 0.0)
        {
            continue;
        }
        double const side = vx * -ny + vy * nx >= 0.0 ? 1.0 : -1.0;
        vx += -inward * nx + side * AROUND * -ny;
        vy += -inward * ny + side * AROUND * nx;
    }
    // The avoidance calculation uses the world axes. Drive in base axes.
    double const c = std::cos(yaw.value());
    double const s = std::sin(yaw.value());
    m_drive.drive(
        { robotik::LinearVelocity(c * vx + s * vy),
          robotik::LinearVelocity(-s * vx + c * vy),
          robotik::AngularVelocity(std::clamp(GAIN * turn, -TURN, TURN)) });
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void GoToSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_drive.stop();
}

} // namespace tidy_room
