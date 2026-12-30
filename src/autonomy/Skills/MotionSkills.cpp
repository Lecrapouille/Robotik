// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Every joint of the robot, in order.
static std::vector<JointId> allJoints(JointSet const& p_joints)
{
    std::vector<JointId> all(p_joints.countJoints());
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        all[i] = static_cast<JointId>(i);
    }
    return all;
}

// -----------------------------------------------------------------------------
//! The joints of a group; all of them without a name, none for a wrong one.
static std::vector<JointId> jointsOf(Robot const& p_robot,
                                     std::string const& p_group)
{
    if (p_group.empty())
    {
        return allJoints(p_robot.getJoints());
    }
    auto const* group = p_robot.findActuator<JointGroup>(p_group);
    return group == nullptr ? std::vector<JointId>{}
                            : std::vector<JointId>{ group->getJoints().begin(),
                                                    group->getJoints().end() };
}

// -----------------------------------------------------------------------------
//! The resources to reserve to move some joints: for each joint, the one that
//! guards the fewest joints, so that a move of the head leaves the arms free.
static std::vector<ResourceRequirement> needsOf(JointSet const& p_joints,
                                                std::span<JointId const> p_ids)
{
    auto const countGuarded = [&p_joints](ResourceId p_resource)
    {
        std::vector<JointId> const all = allJoints(p_joints);
        return std::ranges::count_if(
            all,
            [&](JointId p_id)
            {
                auto const guards = p_joints.getGuards(p_id);
                return std::ranges::find(guards, p_resource) != guards.end();
            });
    };
    std::vector<ResourceRequirement> needs;
    for (JointId const id : p_ids)
    {
        // A joint that no actuator drives has nothing to reserve.
        if (auto const guards = p_joints.getGuards(id); !guards.empty())
        {
            needs.push_back(
                { *std::ranges::min_element(guards, {}, countGuarded) });
        }
    }
    return needs;
}

// -----------------------------------------------------------------------------
static void holdJoints(JointSet& p_joints, std::span<JointId const> p_ids)
{
    for (JointId const id : p_ids)
    {
        p_joints.hold(id);
    }
}

// -----------------------------------------------------------------------------
//! The code of a planning error: its first word when it is a code
//! (@c singular: ...), else @c no_plan.
static std::string codeOf(std::string const& p_error)
{
    std::size_t const colon = p_error.find(':');
    if (colon == std::string::npos || p_error.find(' ') < colon)
    {
        return "no_plan";
    }
    return p_error.substr(0, colon);
}

// -----------------------------------------------------------------------------
//! Plans a joint move of @p_ids to @p_goals and starts it on @p_player. A
//! move of the same joints that plays goes on from its state, speed
//! included; else the move starts from the commanded positions.
static Result<void> startMove(MotionPlayer& p_player,
                              JointSet const& p_joints,
                              std::span<JointId const> p_ids,
                              std::span<double const> p_goals)
{
    bool const same = p_player.isPlaying() &&
                      std::ranges::equal(p_player.getMotion().ids, p_ids);
    MotionState const from =
        same ? p_player.getState() : commandedState(p_joints, p_ids);
    MotionLimits const limits = limitsOf(p_joints, SKILL_SPEED_SCALE);
    ROBOTIK_TRY_LET(motion,
                    planJointMove(p_joints, p_ids, from, p_goals, limits));
    p_player.start(std::move(motion));
    return {};
}

// -----------------------------------------------------------------------------
//! Plays one step of the move. @return SUCCESS once the move is over and
//! every joint of @p_ids is settled at its goal. With an infinite settling
//! speed (a point a path passes through), SUCCESS as soon as every joint is
//! within the tolerance of its goal, while the move still plays: the next
//! move starts from the speed of this one.
static Status playMove(MotionPlayer& p_player,
                       JointSet& p_joints,
                       std::span<JointId const> p_ids,
                       Seconds p_dt,
                       JointTolerance const& p_tolerance)
{
    bool const playing = p_player.update(p_joints, p_dt);
    bool const passing = std::isinf(p_tolerance.angular_speed.value()) &&
                         std::isinf(p_tolerance.linear_speed.value());
    if (playing && !passing)
    {
        return Status::RUNNING;
    }
    // The last sample of the motion is the goal: compare the measures to it.
    Motion const& motion = p_player.getMotion();
    std::size_t const last = (countSamples(motion) - 1U) * motion.joints;
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        JointId const id = p_ids[i];
        double const goal = countSamples(motion) > 0U
                                ? motion.positions[last + i]
                                : p_joints.getPosition(id);
        double const tolerance = p_joints.isPrismatic(id)
                                     ? p_tolerance.length.value()
                                     : p_tolerance.angle.value();
        double const speed = p_joints.isPrismatic(id)
                                 ? p_tolerance.linear_speed.value()
                                 : p_tolerance.angular_speed.value();
        if (std::abs(p_joints.getPosition(id) - goal) > tolerance ||
            std::abs(p_joints.getVelocity(id)) > speed)
        {
            return Status::RUNNING;
        }
    }
    return Status::SUCCESS;
}

// -----------------------------------------------------------------------------
//! True when @p_zone is not zero and the measured frame is within it of the
//! target: the move may end there, and the next one goes on from its speed.
static bool isInZone(Robot const& p_robot,
                     std::string const& p_frame,
                     Pose const& p_target,
                     Length p_zone)
{
    return p_zone.value() > 0.0 &&
           distance(p_robot.requireFramePose(p_frame).position,
                    p_target.position) <= p_zone;
}

// -----------------------------------------------------------------------------
HomeSkill::HomeSkill(std::string p_group, JointTolerance p_tolerance)
    : m_group(std::move(p_group)), m_tolerance(p_tolerance)
{
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement> HomeSkill::getNeeds(Robot const& p_robot) const
{
    return needsOf(p_robot.getJoints(), jointsOf(p_robot, m_group));
}

// -----------------------------------------------------------------------------
void HomeSkill::reset()
{
    m_bound = false;
}

// -----------------------------------------------------------------------------
Status HomeSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    JointSet& joints = p_context.robot.getJoints();
    if (!m_bound)
    {
        m_joints = jointsOf(p_context.robot, m_group);
        if (m_joints.empty())
        {
            return fail("no_joints",
                        m_group.empty()
                            ? std::string("the robot has no joint")
                            : "the group " + m_group + " has no joint");
        }
        std::vector<double> homes;
        for (JointId const id : m_joints)
        {
            homes.push_back(joints.getHome(id));
        }
        if (auto const started = startMove(m_player, joints, m_joints, homes);
            !started)
        {
            return fail(codeOf(started.error()), started.error());
        }
        m_bound = true;
    }
    return playMove(m_player, joints, m_joints, p_dt, m_tolerance);
}

// -----------------------------------------------------------------------------
void HomeSkill::cancel(RobotContext& p_context)
{
    m_player.stop(p_context.robot.getJoints());
    holdJoints(p_context.robot.getJoints(), m_joints);
    m_bound = false;
}

// -----------------------------------------------------------------------------
MoveJointSkill::MoveJointSkill(std::string p_joint,
                               Radians p_target,
                               Radians p_tolerance,
                               AngularVelocity p_speed)
    : m_name(std::move(p_joint)),
      m_move(JointPosture{ .angles = { { m_name, p_target } } },
             JointTolerance{ .angle = p_tolerance, .angular_speed = p_speed })
{
}

// -----------------------------------------------------------------------------
MoveJointSkill::MoveJointSkill(std::string p_joint,
                               Length p_target,
                               Length p_tolerance,
                               LinearVelocity p_speed)
    : m_name(std::move(p_joint)),
      m_move(JointPosture{ .lengths = { { m_name, p_target } } },
             JointTolerance{ .length = p_tolerance, .linear_speed = p_speed })
{
}

// -----------------------------------------------------------------------------
void MoveJointSkill::setGoal(Radians p_target)
{
    m_move.setTargets(JointPosture{ .angles = { { m_name, p_target } } });
}

// -----------------------------------------------------------------------------
void MoveJointSkill::setGoal(Length p_target)
{
    m_move.setTargets(JointPosture{ .lengths = { { m_name, p_target } } });
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveJointSkill::getNeeds(Robot const& p_robot) const
{
    return m_move.getNeeds(p_robot);
}

// -----------------------------------------------------------------------------
void MoveJointSkill::reset()
{
    m_move.reset();
}

// -----------------------------------------------------------------------------
Status MoveJointSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    Status const status = m_move.tick(p_context, p_dt);
    return status == Status::FAILURE ? fail(m_move.failure()) : status;
}

// -----------------------------------------------------------------------------
void MoveJointSkill::cancel(RobotContext& p_context)
{
    m_move.cancel(p_context);
}

// -----------------------------------------------------------------------------
MoveJointsSkill::MoveJointsSkill(JointPosture p_targets,
                                 JointTolerance p_tolerance)
    : m_targets(std::move(p_targets)), m_tolerance(p_tolerance)
{
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::setTargets(JointPosture p_targets)
{
    m_targets = std::move(p_targets);
    m_bound = false;
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveJointsSkill::getNeeds(Robot const& p_robot) const
{
    JointSet const& joints = p_robot.getJoints();
    std::vector<JointId> moved;
    auto const addKnown = [&](auto const& p_targets)
    {
        for (auto const& [name, goal] : p_targets)
        {
            if (JointId const id = joints.find(name); id != NO_JOINT)
            {
                moved.push_back(id);
            }
        }
    };
    addKnown(m_targets.angles);
    addKnown(m_targets.lengths);
    return needsOf(joints, moved);
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::reset()
{
    m_joints.clear();
    m_goals.clear();
    m_bound = false;
}

// -----------------------------------------------------------------------------
Status MoveJointsSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    JointSet& joints = p_context.robot.getJoints();
    if (!m_bound)
    {
        // Find the joints by name, and check the unit of each target.
        std::vector<JointId> found;
        std::vector<double> goals;
        auto const collect = [&](auto const& p_targets, bool p_slides)
        {
            for (auto const& [name, goal] : p_targets)
            {
                JointId const id = joints.find(name);
                if (id == NO_JOINT)
                {
                    return fail("unknown_joint", "no joint " + name);
                }
                if (joints.isPrismatic(id) != p_slides)
                {
                    return fail("wrong_unit",
                                name + (p_slides
                                            ? " turns: give it Radians"
                                            : " slides: give it a Length"));
                }
                found.push_back(id);
                goals.push_back(goal.value());
            }
            return Status::SUCCESS;
        };
        if (collect(m_targets.angles, false) == Status::FAILURE ||
            collect(m_targets.lengths, true) == Status::FAILURE)
        {
            return Status::FAILURE;
        }
        if (found.empty())
        {
            return fail("no_joints", "no joint to move");
        }

        // Plan the move once; the next ticks play it.
        if (auto const started = startMove(m_player, joints, found, goals);
            !started)
        {
            return fail(codeOf(started.error()), started.error());
        }
        m_joints = std::move(found);
        m_goals = std::move(goals);
        m_bound = true;
    }
    return playMove(m_player, joints, m_joints, p_dt, m_tolerance);
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::cancel(RobotContext& p_context)
{
    m_player.stop(p_context.robot.getJoints());
    holdJoints(p_context.robot.getJoints(), m_joints);
    m_bound = false;
}

// -----------------------------------------------------------------------------
MoveTCPSkill::MoveTCPSkill(std::string p_frame,
                           Pose const& p_target,
                           JointTolerance p_tolerance)
    : m_frame(std::move(p_frame)), m_target(p_target), m_tolerance(p_tolerance)
{
}

// -----------------------------------------------------------------------------
void MoveTCPSkill::setGoal(Pose const& p_target)
{
    m_target = p_target;
    m_planned = false;
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveTCPSkill::getNeeds(Robot const& p_robot) const
{
    std::string const& frame = m_frame.empty() ? p_robot.getTool() : m_frame;
    return p_robot.getKinematics().hasFrame(frame)
               ? needsOf(p_robot.getJoints(), p_robot.requireChainJoints(frame))
               : std::vector<ResourceRequirement>{};
}

// -----------------------------------------------------------------------------
void MoveTCPSkill::reset()
{
    m_planned = false;
}

// -----------------------------------------------------------------------------
Status MoveTCPSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    Robot& robot = p_context.robot;
    JointSet& joints = robot.getJoints();
    std::string const& frame = m_frame.empty() ? robot.getTool() : m_frame;
    if (!m_planned)
    {
        // Only the joints that move the frame: a gripper keeps its command.
        m_ids = robot.requireChainJoints(frame);
        if (m_ids.empty())
        {
            return fail("no_joints", "no joint moves " + frame);
        }
        // Turn the target of the tool into a target for each joint.
        auto solution = robot.inverseKinematics(frame, m_target);
        if (!solution)
        {
            return fail("no_ik_solution",
                        "no joint solution brings " + frame + " to the target");
        }
        m_solution = std::move(*solution);
        std::vector<double> goals;
        goals.reserve(m_ids.size());
        for (JointId const id : m_ids)
        {
            goals.push_back(m_solution[id]);
        }
        if (auto const started = startMove(m_player, joints, m_ids, goals);
            !started)
        {
            return fail(codeOf(started.error()), started.error());
        }
        m_planned = true;
    }
    // A point that the path only passes through ends the move early.
    Status const status = playMove(m_player, joints, m_ids, p_dt, m_tolerance);
    if (status == Status::RUNNING && isInZone(robot, frame, m_target, m_zone))
    {
        return Status::SUCCESS;
    }
    return status;
}

// -----------------------------------------------------------------------------
void MoveTCPSkill::cancel(RobotContext& p_context)
{
    m_player.stop(p_context.robot.getJoints());
    holdJoints(p_context.robot.getJoints(), m_ids);
    m_planned = false;
}

// -----------------------------------------------------------------------------
MoveLinearSkill::MoveLinearSkill(std::string p_frame,
                                 Pose const& p_target,
                                 MotionLimits p_limits,
                                 JointTolerance p_tolerance)
    : m_frame(std::move(p_frame)),
      m_target(p_target),
      m_limits(std::move(p_limits)),
      m_tolerance(p_tolerance)
{
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::setGoal(Pose const& p_target)
{
    m_target = p_target;
    m_planned = false;
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveLinearSkill::getNeeds(Robot const& p_robot) const
{
    return needsOf(p_robot.getJoints(), allJoints(p_robot.getJoints()));
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::reset()
{
    m_planned = false;
}

// -----------------------------------------------------------------------------
Status MoveLinearSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    Robot& robot = p_context.robot;
    JointSet& joints = robot.getJoints();
    std::string const& frame = m_frame.empty() ? robot.getTool() : m_frame;
    if (!m_planned)
    {
        MotionLimits const limits =
            m_limits.velocity.empty() ? limitsOf(joints) : m_limits;
        // Moving (the move before had a zone): the planner turns from the
        // motion of the tool into the line, by an arc.
        MotionState const from = commandedState(joints, allJoints(joints));
        auto motion = planLinearMove(robot, from, frame, m_target, limits);
        if (!motion)
        {
            return fail(codeOf(motion.error()), motion.error());
        }
        m_player.start(motion.take());
        m_planned = true;
    }
    Status const status =
        playMove(m_player, joints, m_player.getMotion().ids, p_dt, m_tolerance);
    if (status == Status::RUNNING && isInZone(robot, frame, m_target, m_zone))
    {
        return Status::SUCCESS;
    }
    return status;
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::cancel(RobotContext& p_context)
{
    m_player.stop(p_context.robot.getJoints());
    m_planned = false;
}

// -----------------------------------------------------------------------------
Status StopSkill::tick(RobotContext& p_context, Seconds /*p_dt*/)
{
    JointSet& joints = p_context.robot.getJoints();
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        // Once per joint: a hold at each step would follow a joint that
        // falls. Again for a motor that was cut by a fault and works now.
        if (!m_held || !isPositionMode(joints.getMode(id)))
        {
            joints.hold(id);
        }
    }
    m_held = true;
    return Status::RUNNING;
}

} // namespace robotik
