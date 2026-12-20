// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PickPlaceSkills.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Simulation/Cell/Grasp/ContainerBounds.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include "RobotIK/Common/Math.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string_view>

namespace robotik
{

static constexpr robotik::Length DEFAULT_CUBE_HALF_HEIGHT{ 0.02 };
static constexpr robotik::Length TRANSIT_CLEARANCE_THRESHOLD{ 0.08 };
static constexpr robotik::Length MAX_FINAL_APPROACH_CLEARANCE{ 0.03 };

// -----------------------------------------------------------------------------
//! Half height of the object the gripper holds, from the beliefs of its
//! label; the default cube half height when the size is not known.
static robotik::Length carriedHalfHeight(Beliefs const& p_beliefs,
                                         VacuumGripper const& p_gripper)
{
    WorldObject const* held =
        p_gripper.isHolding() && !p_gripper.getLabel().empty()
            ? p_beliefs.find(p_gripper.getLabel())
            : nullptr;
    if (held == nullptr || held->size.z <= 0.0)
    {
        return DEFAULT_CUBE_HALF_HEIGHT;
    }
    return robotik::Length(held->size.z * 0.5);
}

// -----------------------------------------------------------------------------
//! If the clearance is greater than the transit clearance threshold,
//! return the clearance. Otherwise, return the minimum of the clearance and the
//! final approach clearance.
static robotik::Length clearanceAboveCavity(robotik::Length p_clearance)
{
    // Transit keeps full clearance; Reach (≈ 0) caps at 3 cm above the cavity.
    if (p_clearance >= TRANSIT_CLEARANCE_THRESHOLD)
    {
        return p_clearance;
    }
    return std::min(p_clearance, MAX_FINAL_APPROACH_CLEARANCE);
}

// -----------------------------------------------------------------------------
//! TCP height over an open box. @p_at is the believed centre (perception or
//! the scenario prior). The wall layout comes from the shape in the world
//! file.
static std::optional<robotik::Length>
tcpHeightOverOpenBox(ecs::Shape const& p_box,
                     Beliefs const& p_beliefs,
                     VacuumGripper const& p_gripper,
                     robotik::Length p_clearance,
                     Vector3 const& p_at)
{
    std::optional<scene::ContainerInner> const inner =
        scene::innerBounds(p_box, p_at);
    if (!inner)
    {
        return std::nullopt;
    }

    robotik::Length const half = carriedHalfHeight(p_beliefs, p_gripper);
    robotik::Length const above = clearanceAboveCavity(p_clearance);
    return robotik::Length(inner->floor_z) + half * 2.0 + above +
           p_gripper.getLength();
}

// -----------------------------------------------------------------------------
VacuumGripper* findGripper(Robot& p_robot, std::string const& p_name)
{
    return p_name.empty() ? p_robot.getActuators().findFirst<VacuumGripper>()
                          : p_robot.findActuator<VacuumGripper>(p_name);
}

// -----------------------------------------------------------------------------
VacuumGripper const* findGripper(Robot const& p_robot,
                                 std::string const& p_name)
{
    return p_name.empty() ? p_robot.getActuators().findFirst<VacuumGripper>()
                          : p_robot.findActuator<VacuumGripper>(p_name);
}

// -----------------------------------------------------------------------------
ApproachSkill::ApproachSkill(std::string p_object,
                             robotik::Length p_clearance,
                             std::string p_gripper,
                             std::optional<ecs::Shape> p_container,
                             Path p_path,
                             robotik::Length p_zone)
    : m_object(std::move(p_object)),
      m_clearance(p_clearance),
      m_gripper(std::move(p_gripper)),
      m_container(std::move(p_container)),
      m_path(p_path),
      m_zone(p_zone)
{
}

// -----------------------------------------------------------------------------
void ApproachSkill::reset()
{
    m_planned = false;
    m_move.reset();
    m_line.reset();
}

// -----------------------------------------------------------------------------
Status ApproachSkill::tick(RobotContext& p_context, robotik::Seconds p_dt)
{
    if (!m_planned)
    {
        // Believed pose from perception (or a perception mock), not ECS ground truth.
        WorldObject const* object = p_context.beliefs.find(m_object);
        VacuumGripper const* gripper = findGripper(p_context.robot, m_gripper);
        if (object == nullptr)
        {
            return fail("unknown_object", m_object + " is not in the beliefs");
        }
        if (gripper == nullptr)
        {
            return fail("no_gripper", "no vacuum gripper on the robot");
        }

        // Default target: hover above the object's reported top + clearance.
        Vector3 at = object->position;
        double const yaw = std::atan2(at.y, at.x);
        robotik::Length height = robotik::Length(top(*object).value()) +
                                 m_clearance + gripper->getLength();

        // If the object is a box, calculate the TCP height above the inner
        // floor.
        if (m_container)
        {
            if (std::optional<robotik::Length> over_box = tcpHeightOverOpenBox(
                    *m_container, p_context.beliefs, *gripper, m_clearance, at))
            {
                height = *over_box;
            }
        }

        // Create the target pose.
        Pose const target{
            { at.x, at.y, height.value() },
            { 0.0, std::cos(yaw * 0.5), std::sin(yaw * 0.5), 0.0 }
        };

        // A vertical move is a straight line; a move from far a joint move.
        Pose const cup = p_context.robot.requireFramePose(gripper->getLink());
        double const dx = cup.position.x - target.position.x;
        double const dy = cup.position.y - target.position.y;
        bool const vertical =
            std::sqrt(dx * dx + dy * dy) < VERTICAL_TOLERANCE.value();
        m_linear = m_path == Path::Linear || (m_path == Path::Auto && vertical);
        m_move = MoveTCPSkill(gripper->getLink(), target);
        m_line = MoveLinearSkill(gripper->getLink(), target);
        // A lift ends without a stop; a descent stops on the object.
        if (target.position.z > cup.position.z)
        {
            m_line.setZone(m_zone);
        }
        m_planned = true;
    }

    // Tick the move skill.
    Skill& move = m_linear ? static_cast<Skill&>(m_line) : m_move;
    Status const status = move.tick(p_context, p_dt);
    return status == Status::FAILURE ? fail(move.failure()) : status;
}

// -----------------------------------------------------------------------------
void ApproachSkill::cancel(RobotContext& p_context)
{
    if (m_linear)
    {
        m_line.cancel(p_context);
    }
    else
    {
        m_move.cancel(p_context);
    }
}

// -----------------------------------------------------------------------------
GraspSkill::GraspSkill(std::string p_object,
                       std::string p_gripper,
                       robotik::Seconds p_timeout)
    : m_object(std::move(p_object)),
      m_gripper(std::move(p_gripper)),
      m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
Status GraspSkill::tick(RobotContext& p_context, robotik::Seconds p_dt)
{
    // Find the gripper by name.
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
    if (gripper == nullptr)
    {
        return fail("no_gripper", "no vacuum gripper on the robot");
    }

    // Turn on the vacuum.
    gripper->setSuction(true);

    // Success when the vacuum holds: the cup took the object it was sent to.
    if (gripper->isHolding())
    {
        gripper->setLabel(m_object);
        return Status::SUCCESS;
    }

    // If the timeout has been reached, turn off the vacuum and return failure.
    m_waited += p_dt;
    if (m_waited > m_timeout)
    {
        gripper->setSuction(false);
        return fail("grasp_not_confirmed",
                    "suction holds nothing after " +
                        std::to_string(m_timeout.value()) + " s");
    }

    // Otherwise, return running.
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
void GraspSkill::cancel(RobotContext& p_context)
{
    if (VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
        gripper != nullptr && !gripper->isHolding())
    {
        gripper->setSuction(false);
    }
}

// -----------------------------------------------------------------------------
std::string heldObject(Robot const& p_robot, std::string const& p_name)
{
    VacuumGripper const* gripper = findGripper(p_robot, p_name);
    return gripper != nullptr && gripper->isHolding() ? gripper->getLabel()
                                                      : std::string{};
}

// -----------------------------------------------------------------------------
ReleaseSkill::ReleaseSkill(std::string p_gripper, robotik::Seconds p_timeout)
    : m_gripper(std::move(p_gripper)), m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
Status ReleaseSkill::tick(RobotContext& p_context, robotik::Seconds p_dt)
{
    // Find the gripper by name.
    VacuumGripper* gripper = findGripper(p_context.robot, m_gripper);
    if (gripper == nullptr)
    {
        return fail("no_gripper", "no vacuum gripper on the robot");
    }

    // Turn off the vacuum.
    gripper->setSuction(false);
    if (!gripper->isHolding())
    {
        return Status::SUCCESS;
    }

    // Timeout has been reached ?
    m_waited += p_dt;
    if (m_waited > m_timeout)
    {
        return fail("release_not_confirmed",
                    "the object is still held after the suction stopped");
    }
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
DetectSkill::DetectSkill(std::string p_object, robotik::Seconds p_timeout)
    : m_object(std::move(p_object)), m_timeout(p_timeout)
{
}

// -----------------------------------------------------------------------------
Status DetectSkill::tick(RobotContext& p_context, robotik::Seconds /*p_dt*/)
{
    // If the skill has not started, start it and record the observations at the
    // start.
    if (!m_started)
    {
        m_start = p_context.time;
        m_started = true;

        // Ignore detections from before this attempt (e.g. stale camera frame).
        if (WorldObject const* prior = p_context.beliefs.find(m_object))
        {
            m_observations_at_start = prior->observations;
        }
    }

    // Find the object by name.
    WorldObject const* object = p_context.beliefs.find(m_object);
    if (object == nullptr)
    {
        return fail("unknown_object", m_object + " is not in the beliefs");
    }

    // Check if the object is fresh and has been seen since the start.
    bool const fresh = object->observations > m_observations_at_start;
    if (fresh && object->seen >= m_start)
    {
        return Status::SUCCESS;
    }

    // Timeout has been reached ?
    if (p_context.time - m_start > m_timeout)
    {
        return fail("not_seen",
                    m_object + " not seen by the camera within " +
                        std::to_string(static_cast<int>(m_timeout.value())) +
                        " s");
    }
    return Status::RUNNING;
}

} // namespace robotik
