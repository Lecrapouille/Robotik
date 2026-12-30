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
static constexpr double SPEED = 0.6;
static constexpr double GAIN = 2.0;
//! The base is there closer than this (m).
static constexpr double ARRIVED = 0.015;
//! The base faces the object closer than this (rad), and turns at most this
//! fast (rad/s).
static constexpr double FACING = 0.02;
static constexpr double TURN = 1.2;
//! The base keeps its centre this far from the other objects (m): half its
//! diagonal, and a margin.
static constexpr double KEEP_AWAY = 0.48;
//! Side speed that takes the base around an object (m/s).
static constexpr double AROUND = 0.35;
//! Distance on the floor between the centre of the base and the edge of the
//! object it works on (m): the arm reaches it, the base does not touch it.
static constexpr double STANDOFF = 0.45;
//! Places around an object where the base may stop.
static constexpr int PLACES = 24;
//! A trip that lasts longer is lost (s).
static constexpr double TRIP_TIMEOUT = 25.0;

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
            p_context.robots,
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
//! Keep the nearest free approach point on the ring around the object.
void GoToSkill::chooseGoal(Vector3 const& p_position,
                           Vector3 const& p_object,
                           double p_away)
{
    for (int i = 0; i < PLACES; ++i)
    {
        double const angle = 2.0 * std::numbers::pi * i / PLACES;
        Vector3 const place(p_object.x + p_away * std::cos(angle),
                            p_object.y + p_away * std::sin(angle),
                            p_position.z);
        bool const room = std::ranges::none_of(
            m_obstacles,
            [&place](Vector3 const& p_other)
            { return flat(place, p_other) < KEEP_AWAY; });
        if (room && (!m_goal || flat(place, p_position) <
                                    flat(*m_goal, p_position)))
        {
            m_goal = place;
        }
    }
}

// -----------------------------------------------------------------------------
//! Deflect the world velocity around nearby obstacles in observation order.
bool GoToSkill::avoid(Vector3 const& p_position, double& p_vx, double& p_vy) const
{
    for (Vector3 const& other : m_obstacles)
    {
        double const apart = flat(p_position, other);
        // No outward normal exists at the centre of an obstacle.
        if (apart == 0.0)
        {
            return false;
        }
        double const nx = (p_position.x - other.x) / apart;
        double const ny = (p_position.y - other.y) / apart;
        double const inward = p_vx * nx + p_vy * ny;
        if (apart > KEEP_AWAY || inward >= 0.0)
        {
            continue;
        }
        // Remove the inward component and slide along the closest tangent.
        double const side = p_vx * -ny + p_vy * nx >= 0.0 ? 1.0 : -1.0;
        p_vx += -inward * nx + side * AROUND * -ny;
        p_vy += -inward * ny + side * AROUND * nx;
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Check distance and heading together before handing off to the arm.
Status GoToSkill::driveToGoal(robotik::Pose const& p_pose,
                              Vector3 const& p_object)
{
    double const left = flat(*m_goal, p_pose.position);
    // The base faces the object: the arm works in front of it.
    double const face = std::atan2(p_object.y - m_goal->y,
                                   p_object.x - m_goal->x);
    robotik::Radians const yaw = robotik::yaw(p_pose.rotation);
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
        std::atan2(m_goal->y - p_pose.position.y, m_goal->x - p_pose.position.x);
    double vx = speed * std::cos(heading);
    double vy = speed * std::sin(heading);
    if (!avoid(p_pose.position, vx, vy))
    {
        m_drive.stop();
        return fail("no_way", "obstacle at the centre of the base");
    }
    m_drive.drive(robotik::toBaseVelocity(
        yaw,
        robotik::LinearVelocity(vx),
        robotik::LinearVelocity(vy),
        robotik::AngularVelocity(std::clamp(GAIN * turn, -TURN, TURN))));
    return Status::RUNNING;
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
    robotik::Pose const pose = p_context.robot.base().pose;
    // The target stays fixed during this trip. Other toys can move.
    collectObstacles(p_context, m_object, m_obstacles);
    if (!m_goal)
    {
        double const radius = 0.5 * std::max(object->size.x, object->size.y);
        chooseGoal(pose.position, object->position, STANDOFF + radius);
        if (!m_goal)
        {
            m_drive.stop();
            return fail("no_room", "no free place around " + m_object);
        }
    }

    m_elapsed += p_dt;
    return driveToGoal(pose, object->position);
}

// -----------------------------------------------------------------------------
void GoToSkill::cancel(robotik::RobotContext& /*p_context*/)
{
    m_drive.stop();
}

} // namespace tidy_room
