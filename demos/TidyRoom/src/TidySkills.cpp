// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidySkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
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
//! Time given to the vacuum (s).
#define VACUUM_TIMEOUT 0.5

namespace tidy_room
{

// -----------------------------------------------------------------------------
robotik::VacuumGripper const* cupOf(robotik::Robot const& p_robot)
{
    return p_robot.getActuators().findFirst<robotik::VacuumGripper>();
}

// -----------------------------------------------------------------------------
std::string heldBy(robotik::Robot const& p_robot)
{
    robotik::VacuumGripper const* cup = cupOf(p_robot);
    return cup != nullptr && cup->isHolding() ? cup->getLabel() : std::string();
}

// -----------------------------------------------------------------------------
//! Distance on the floor.
static double flat(Vector3 const& p_a, Vector3 const& p_b)
{
    return std::hypot(p_a.x - p_b.x, p_a.y - p_b.y);
}

// -----------------------------------------------------------------------------
//! The objects on the way: all but the one of the trip and the one held.
static std::vector<Vector3> obstacles(robotik::RobotContext const& p_context,
                                      std::string const& p_object)
{
    std::vector<Vector3> result;
    for (robotik::WorldObject const& other : p_context.beliefs.objects())
    {
        bool const held =
            std::ranges::any_of(p_context.team,
                                [&other](robotik::Robot const* p_robot)
                                { return heldBy(*p_robot) == other.name; });
        if (other.name != p_object && !held)
        {
            result.push_back(other.position);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
GoToSkill::GoToSkill(std::string p_object) : m_object(std::move(p_object)) {}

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
        return fail("unknown_object", m_object + " is not in the beliefs");
    }
    auto& base = p_context.robot.requireActuator<robotik::MobileBase>("drive");
    robotik::Pose const pose = p_context.robot.getBase().pose;
    std::vector<Vector3> const others = obstacles(p_context, m_object);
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
                others,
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
        base.stop();
        return Status::SUCCESS;
    }
    if (m_elapsed.value() > TRIP_TIMEOUT)
    {
        base.stop();
        return fail("no_way", "the base does not reach " + m_object);
    }

    // Straight to the goal, slower at the end; around what is on the way.
    double const speed = std::min(SPEED, GAIN * left);
    double const heading =
        std::atan2(m_goal->y - pose.position.y, m_goal->x - pose.position.x);
    double vx = speed * std::cos(heading);
    double vy = speed * std::sin(heading);
    for (Vector3 const& other : others)
    {
        double const apart = flat(pose.position, other);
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
    double const c = std::cos(yaw.value());
    double const s = std::sin(yaw.value());
    base.drive(
        { robotik::LinearVelocity(c * vx + s * vy),
          robotik::LinearVelocity(-s * vx + c * vy),
          robotik::AngularVelocity(std::clamp(GAIN * turn, -TURN, TURN)) });
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void GoToSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.requireActuator<robotik::MobileBase>("drive").stop();
}

// -----------------------------------------------------------------------------
AboveSkill::AboveSkill(std::string p_object, robotik::Length p_clearance)
    : m_object(std::move(p_object)), m_clearance(p_clearance)
{
}

// -----------------------------------------------------------------------------
void AboveSkill::reset()
{
    m_planned = false;
    m_move.reset();
}

// -----------------------------------------------------------------------------
Status AboveSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    if (!m_planned)
    {
        robotik::WorldObject const* object = p_context.beliefs.find(m_object);
        robotik::VacuumGripper const* cup = cupOf(p_context.robot);
        if (object == nullptr || cup == nullptr)
        {
            return fail("unknown_object", m_object + " is not in the beliefs");
        }
        Vector3 const at = robotik::toBase(
            p_context,
            { object->position.x,
              object->position.y,
              (robotik::top(*object) + m_clearance + cup->getLength())
                  .value() });
        // Half a turn from the yaw that faces the point: the wrist stays far
        // from its limit.
        double const yaw = std::atan2(at.y, at.x) + std::numbers::pi;
        m_move = robotik::MoveTCPSkill(
            cup->getLink(),
            { at, { 0.0, std::cos(yaw * 0.5), std::sin(yaw * 0.5), 0.0 } });
        m_planned = true;
    }
    Status const status = m_move.tick(p_context, p_dt);
    return status == Status::FAILURE ? fail(m_move.failure()) : status;
}

// -----------------------------------------------------------------------------
void AboveSkill::cancel(robotik::RobotContext& p_context)
{
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
GraspSkill::GraspSkill(std::string p_object) : m_object(std::move(p_object)) {}

// -----------------------------------------------------------------------------
void GraspSkill::reset()
{
    m_waited = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
Status GraspSkill::tick(robotik::RobotContext& p_context, robotik::Seconds p_dt)
{
    auto& cup =
        p_context.robot.requireActuator<robotik::VacuumGripper>("gripper");
    cup.setSuction(true);
    if (cup.isHolding())
    {
        cup.setLabel(m_object);
        return Status::SUCCESS;
    }
    m_waited += p_dt;
    if (m_waited.value() > VACUUM_TIMEOUT)
    {
        cup.setSuction(false);
        return fail("grasp_not_confirmed", "the vacuum holds nothing");
    }
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void GraspSkill::cancel(robotik::RobotContext& p_context)
{
    auto& cup =
        p_context.robot.requireActuator<robotik::VacuumGripper>("gripper");
    if (!cup.isHolding())
    {
        cup.setSuction(false);
    }
}

// -----------------------------------------------------------------------------
void ReleaseSkill::reset()
{
    m_waited = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
Status ReleaseSkill::tick(robotik::RobotContext& p_context,
                          robotik::Seconds p_dt)
{
    auto& cup =
        p_context.robot.requireActuator<robotik::VacuumGripper>("gripper");
    cup.setSuction(false);
    if (!cup.isHolding())
    {
        return Status::SUCCESS;
    }
    m_waited += p_dt;
    return m_waited.value() > VACUUM_TIMEOUT
               ? fail("release_not_confirmed", "the toy is still held")
               : Status::RUNNING;
}

} // namespace tidy_room
