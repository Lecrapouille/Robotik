// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Motion/LinePlanner.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "runtime/Robot/JointInternals.hpp"
#include "runtime/Robot/Motion/LineModel.hpp"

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
        return allJoints(p_robot.joints());
    }
    auto const* group = p_robot.findActuator<JointGroup>(p_group);
    return group == nullptr ? std::vector<JointId>{}
                            : std::vector<JointId>{ group->joints().begin(),
                                                    group->joints().end() };
}

// -----------------------------------------------------------------------------
//! The resources to reserve to move some joints: for each joint, the one that
//! guards the fewest joints, so that a move of the head leaves the arms free.
static std::vector<ResourceRequirement> needsOf(JointSet const& p_joints,
                                                std::span<JointId const> p_ids)
{
    std::vector<ResourceRequirement> needs;
    for (JointId const id : p_ids)
    {
        // A joint that no actuator drives has nothing to reserve.
        if (ResourceId const guard =
                JointInternals::findNarrowestGuard(p_joints, id);
            guard != NO_RESOURCE)
        {
            needs.push_back({ guard });
        }
    }
    return needs;
}

// -----------------------------------------------------------------------------
//! The end of a move. @return SUCCESS once it is over and every joint is
//! settled at its goal. With an infinite settling speed (a point a path passes
//! through), SUCCESS as soon as every joint is within the tolerance of its
//! goal, while the move still plays: the next move starts from the speed of
//! this one.
static Status arrive(bool p_playing,
                     JointSet const& p_joints,
                     std::span<JointId const> p_ids,
                     std::span<double const> p_goal,
                     JointTolerance const& p_tolerance)
{
    bool const passing = std::isinf(p_tolerance.angular_speed.value()) &&
                         std::isinf(p_tolerance.linear_speed.value());
    if (p_playing && !passing)
    {
        return Status::RUNNING;
    }
    for (std::size_t i = 0; i < p_ids.size(); ++i)
    {
        JointId const id = p_ids[i];
        double const tolerance = p_joints.isPrismatic(id)
                                     ? p_tolerance.length.value()
                                     : p_tolerance.angle.value();
        double const speed = p_joints.isPrismatic(id)
                                 ? p_tolerance.linear_speed.value()
                                 : p_tolerance.angular_speed.value();
        if (std::abs(p_joints.position(id) - p_goal[i]) > tolerance ||
            std::abs(p_joints.velocity(id)) > speed)
        {
            return Status::RUNNING;
        }
    }
    return Status::SUCCESS;
}

// -----------------------------------------------------------------------------
//! Plays one step of a joint move.
static Status playMove(JointMover& p_mover,
                       JointSet& p_joints,
                       Seconds p_dt,
                       JointTolerance const& p_tolerance)
{
    bool const playing = p_mover.update(p_joints, p_dt);
    return arrive(
        playing, p_joints, p_mover.ids(), p_mover.goal(), p_tolerance);
}

// -----------------------------------------------------------------------------
//! True when @p_zone is not zero and the measured frame is within it of the
//! target: the move may end there, and the next one goes on from its speed.
static bool isInZone(Robot const& p_robot,
                     LinkRef const& p_link,
                     Pose const& p_target,
                     Length p_zone)
{
    return p_zone.value() > 0.0 && distance(p_robot.framePose(p_link).position,
                                            p_target.position) <= p_zone;
}

// -----------------------------------------------------------------------------
HomeSkill::HomeSkill(std::string p_group, JointTolerance p_tolerance)
    : m_group(std::move(p_group)), m_tolerance(p_tolerance)
{
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement> HomeSkill::needs(Robot const& p_robot) const
{
    return needsOf(p_robot.joints(), jointsOf(p_robot, m_group));
}

// -----------------------------------------------------------------------------
void HomeSkill::prepare(Robot const& p_robot)
{
    std::vector<JointId> ids = jointsOf(p_robot, m_group);
    if (!ids.empty())
    {
        m_goals.resize(ids.size());
        // Joints of the robot: refused ones are no joint, and tick says it.
        (void)m_mover.prepare(p_robot.joints(), std::move(ids));
    }
}

// -----------------------------------------------------------------------------
void HomeSkill::reset()
{
    m_started = false;
}

// -----------------------------------------------------------------------------
Status HomeSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    JointSet& joints = p_context.robot.joints();
    if (!m_started)
    {
        if (m_mover.ids().empty())
        {
            prepare(p_context.robot);
        }
        std::span<JointId const> const ids = m_mover.ids();
        if (ids.empty())
        {
            return fail("no_joints",
                        m_group.empty()
                            ? std::string("the robot has no joint")
                            : "the group " + m_group + " has no joint");
        }
        for (std::size_t i = 0; i < ids.size(); ++i)
        {
            m_goals[i] = joints.home(ids[i]);
        }
        if (auto const started =
                m_mover.start(joints, m_goals, SKILL_SPEED_SCALE);
            !started)
        {
            return fail(detail::codeOf(started.error()), started.error());
        }
        m_started = true;
    }
    return playMove(m_mover, joints, p_dt, m_tolerance);
}

// -----------------------------------------------------------------------------
void HomeSkill::cancel(RobotContext& p_context)
{
    m_mover.stop(p_context.robot.joints());
    m_started = false;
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
    if (!m_move.changeTarget(m_name, p_target))
    {
        m_move.setTargets(JointPosture{ .angles = { { m_name, p_target } } });
    }
}

// -----------------------------------------------------------------------------
void MoveJointSkill::setGoal(Length p_target)
{
    if (!m_move.changeTarget(m_name, p_target))
    {
        m_move.setTargets(JointPosture{ .lengths = { { m_name, p_target } } });
    }
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveJointSkill::needs(Robot const& p_robot) const
{
    return m_move.needs(p_robot);
}

// -----------------------------------------------------------------------------
void MoveJointSkill::prepare(Robot const& p_robot)
{
    // Two robots of one kind have the same names. The handle knows its robot,
    // and throws on another one: a mistake in the code.
    std::visit(
        [&p_robot]<class Joint>(Joint const& p_joint)
        {
            if constexpr (!std::is_same_v<Joint, std::monostate>)
            {
                (void)p_robot.joints().name(p_joint);
            }
        },
        m_joint);
    m_move.prepare(p_robot);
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
    m_started = false;
}

// -----------------------------------------------------------------------------
//! Changes a value of a table that has the joint already.
template <class Table, class Position>
static bool
change(Table& p_table, std::string const& p_joint, Position p_target)
{
    auto const found = p_table.find(p_joint);
    if (found == p_table.end())
    {
        return false;
    }
    found->second = p_target;
    return true;
}

// -----------------------------------------------------------------------------
bool MoveJointsSkill::changeTarget(std::string const& p_joint, Radians p_target)
{
    bool const changed = change(m_targets.angles, p_joint, p_target);
    m_started = m_started && !changed;
    return changed;
}

// -----------------------------------------------------------------------------
bool MoveJointsSkill::changeTarget(std::string const& p_joint, Length p_target)
{
    bool const changed = change(m_targets.lengths, p_joint, p_target);
    m_started = m_started && !changed;
    return changed;
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveJointsSkill::needs(Robot const& p_robot) const
{
    JointSet const& joints = p_robot.joints();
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
SkillFailure MoveJointsSkill::bind(JointSet const& p_joints)
{
    std::vector<JointId> ids;
    SkillFailure wrong;
    auto const collect = [&](auto const& p_targets, bool p_slides)
    {
        for (auto const& [name, goal] : p_targets)
        {
            JointId const id = p_joints.find(name);
            if (id == NO_JOINT)
            {
                wrong = { "unknown_joint", "no joint " + name };
                return;
            }
            if (p_joints.isPrismatic(id) != p_slides)
            {
                wrong = { "wrong_unit",
                          name + (p_slides ? " turns: give it Radians"
                                           : " slides: give it a Length") };
                return;
            }
            ids.push_back(id);
        }
    };
    collect(m_targets.angles, false);
    if (wrong.code.empty())
    {
        collect(m_targets.lengths, true);
    }
    if (wrong.code.empty() && ids.empty())
    {
        wrong = { "no_joints", "no joint to move" };
    }
    if (wrong.code.empty())
    {
        m_goals.resize(ids.size());
        // The same joints: a move that plays goes on toward its new goal.
        if (!std::ranges::equal(ids, m_mover.ids()))
        {
            if (auto const ready = m_mover.prepare(p_joints, std::move(ids));
                !ready)
            {
                return SkillFailure{ "no_joints", ready.error() };
            }
        }
        m_bound = true;
    }
    return wrong;
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::prepare(Robot const& p_robot)
{
    // What is wrong is said by the run that needs it.
    (void)bind(p_robot.joints());
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::reset()
{
    m_started = false;
}

// -----------------------------------------------------------------------------
Status MoveJointsSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    JointSet& joints = p_context.robot.joints();
    if (!m_bound)
    {
        if (SkillFailure wrong = bind(joints); !wrong.code.empty())
        {
            return fail(std::move(wrong));
        }
    }
    if (!m_started)
    {
        // The order of bind: no search by name.
        std::size_t i = 0U;
        for (auto const& [name, goal] : m_targets.angles)
        {
            m_goals[i++] = goal.value();
        }
        for (auto const& [name, goal] : m_targets.lengths)
        {
            m_goals[i++] = goal.value();
        }
        // Plan the move once; the next ticks play it.
        if (auto const started =
                m_mover.start(joints, m_goals, SKILL_SPEED_SCALE);
            !started)
        {
            return fail(detail::codeOf(started.error()), started.error());
        }
        m_started = true;
    }
    return playMove(m_mover, joints, p_dt, m_tolerance);
}

// -----------------------------------------------------------------------------
void MoveJointsSkill::cancel(RobotContext& p_context)
{
    m_mover.stop(p_context.robot.joints());
    m_started = false;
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
std::vector<ResourceRequirement> MoveTCPSkill::needs(Robot const& p_robot) const
{
    std::string const& frame = m_frame.empty() ? p_robot.tool() : m_frame;
    return p_robot.kinematics().hasFrame(frame)
               ? needsOf(p_robot.joints(), p_robot.requireChainJoints(frame))
               : std::vector<ResourceRequirement>{};
}

// -----------------------------------------------------------------------------
void MoveTCPSkill::prepare(Robot const& p_robot)
{
    std::string const& frame = m_frame.empty() ? p_robot.tool() : m_frame;
    if (!p_robot.kinematics().hasFrame(frame))
    {
        return; // The run that needs it says it.
    }
    // Only the joints that move the frame: a gripper keeps its command.
    std::vector<JointId> ids = p_robot.requireChainJoints(frame);
    if (ids.empty())
    {
        return;
    }
    m_link = p_robot.requireLink(frame);
    m_frame_index = p_robot.kinematics().frameId(frame);
    m_solution.resize(p_robot.kinematics().countQ());
    m_goals.resize(ids.size());
    m_bound = bool(m_mover.prepare(p_robot.joints(), std::move(ids)));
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
    JointSet& joints = robot.joints();
    if (!m_bound)
    {
        prepare(robot);
    }
    if (!m_bound)
    {
        std::string const& frame = m_frame.empty() ? robot.tool() : m_frame;
        // An unknown frame is a mistake in the code: this call says it.
        (void)robot.requireChainJoints(frame);
        return fail("no_joints", "no joint moves " + frame);
    }
    if (!m_planned)
    {
        // Turn the target of the tool into a target for each joint.
        Kinematics const& kinematics = robot.kinematics();
        if (!kinematics.solveIK(m_frame_index,
                                m_target,
                                kinematics.configuration(),
                                m_solution))
        {
            return fail("no_ik_solution",
                        "no joint solution brings " +
                            (m_frame.empty() ? robot.tool() : m_frame) +
                            " to the target");
        }
        std::span<JointId const> const ids = m_mover.ids();
        for (std::size_t i = 0; i < ids.size(); ++i)
        {
            int const index = robot.model().q_indices[ids[i]];
            m_goals[i] = index >= 0
                             ? m_solution[static_cast<std::size_t>(index)]
                             : joints.position(ids[i]);
        }
        if (auto const started =
                m_mover.start(joints, m_goals, SKILL_SPEED_SCALE);
            !started)
        {
            return fail(detail::codeOf(started.error()), started.error());
        }
        m_planned = true;
    }
    // A point that the path only passes through ends the move early.
    Status const status = playMove(m_mover, joints, p_dt, m_tolerance);
    if (status == Status::RUNNING && isInZone(robot, m_link, m_target, m_zone))
    {
        return Status::SUCCESS;
    }
    return status;
}

// -----------------------------------------------------------------------------
void MoveTCPSkill::cancel(RobotContext& p_context)
{
    m_mover.stop(p_context.robot.joints());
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
    m_ticket = 0U;
    m_start.clear();
}

// -----------------------------------------------------------------------------
Result<void> MoveLinearSkill::plan(Robot const& p_robot,
                                   JointPosture const& p_from)
{
    prepare(p_robot);
    m_ahead = true;
    JointSet const& joints = p_robot.joints();
    MotionState from = commandedState(joints, allJoints(joints));
    std::ranges::fill(from.velocity, 0.0);
    std::ranges::fill(from.acceleration, 0.0);
    m_start.clear();
    m_planned = false;
    auto const place = [&](auto const& p_table, bool p_slides) -> Result<void>
    {
        for (auto const& [name, position] : p_table)
        {
            JointId const id = joints.find(name);
            if (id == NO_JOINT || joints.isPrismatic(id) != p_slides)
            {
                return robotik::failure("no joint '" + name + "' that " +
                                        (p_slides ? "slides" : "turns"));
            }
            from.position[id] = position.value();
        }
        return success();
    };
    ROBOTIK_TRY(place(p_from.angles, false));
    ROBOTIK_TRY(place(p_from.lengths, true));
    ROBOTIK_TRY_LET(motion,
                    planLinearMove(p_robot,
                                   from,
                                   m_frame.empty() ? p_robot.tool() : m_frame,
                                   m_target,
                                   m_limits.velocity.empty() ? limitsOf(joints)
                                                             : m_limits));
    m_player.start(std::move(motion));
    m_start = std::move(from.position);
    return success();
}

// -----------------------------------------------------------------------------
std::vector<ResourceRequirement>
MoveLinearSkill::needs(Robot const& p_robot) const
{
    return needsOf(p_robot.joints(), allJoints(p_robot.joints()));
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::prepare(Robot const& p_robot)
{
    std::string const& frame = m_frame.empty() ? p_robot.tool() : m_frame;
    if (p_robot.kinematics().hasFrame(frame)) // else the run says it
    {
        m_link = p_robot.requireLink(frame);
    }
    m_frame_index = p_robot.kinematics().frameId(frame);
    m_player.reserve(p_robot.joints().countJoints());
    m_prepared = true;
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::reset()
{
    m_planned = false;
    m_ticket = 0U; // The answer for the run before is not for this one.
}

// -----------------------------------------------------------------------------
bool MoveLinearSkill::isAtFirstRow(JointSet const& p_joints) const
{
    Motion const& motion = m_player.motion();
    for (std::size_t i = 0; i < motion.ids.size(); ++i)
    {
        JointId const id = motion.ids[i];
        double const now = isPositionMode(p_joints.mode(id))
                               ? p_joints.target(id)
                               : p_joints.position(id);
        double const tolerance = p_joints.isPrismatic(id)
                                     ? m_tolerance.length.value()
                                     : m_tolerance.angle.value();
        if (!(std::abs(now - motion.positions[i]) <= tolerance))
        {
            return false;
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
Status MoveLinearSkill::await(Robot const& p_robot, LinePlanner& p_planner)
{
    JointSet const& joints = p_robot.joints();
    switch (p_planner.poll(m_ticket))
    {
        case LinePlanner::Progress::WAITING:
            return Status::RUNNING;
        case LinePlanner::Progress::REFUSED:
        {
            m_ticket = 0U;
            LinePlanner::Refusal refusal = p_planner.takeRefusal();
            return fail(std::move(refusal.code), std::move(refusal.why));
        }
        case LinePlanner::Progress::READY:
            m_ticket = 0U;
            p_planner.takeLine(m_player);
            if (isAtFirstRow(joints))
            {
                return Status::SUCCESS;
            }
            break; // The arm moved (a fault): a new line from here.
        case LinePlanner::Progress::NONE:
            break; // Not asked, or another skill asked after this one.
    }
    if (!m_prepared)
    {
        prepare(p_robot);
    }
    // The line starts from rest, because the arm cannot wait while it moves.
    // Nobody commands the joints now: they brake (JointSet::follow).
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        if (std::abs(joints.referenceVelocity(id)) > 1e-6)
        {
            return Status::RUNNING;
        }
    }
    m_ticket = p_planner.ask(joints, m_frame_index, m_target, m_limits);
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
Status MoveLinearSkill::tick(RobotContext& p_context, Seconds p_dt)
{
    Robot& robot = p_context.robot;
    JointSet& joints = robot.joints();
    // The two failures below are short words, which need no memory: this skill
    // is then in a loop that must be on time.
    bool const ready = m_ahead && !m_start.empty();
    if (!m_planned && !ready && p_context.planner != nullptr)
    {
        if (Status const status = await(robot, *p_context.planner);
            status != Status::SUCCESS)
        {
            return status;
        }
        m_planned = true;
    }
    if (!m_planned && m_ahead && !ready)
    {
        return fail("not_planned", "call plan first");
    }
    if (!m_planned && m_ahead)
    {
        for (JointId id = 0; id < m_start.size(); ++id)
        {
            bool const slides = joints.isPrismatic(id);
            double const error = std::abs(joints.position(id) - m_start[id]);
            if (!(error <= (slides ? m_tolerance.length.value()
                                   : m_tolerance.angle.value())) ||
                !(std::abs(joints.velocity(id)) <=
                  (slides ? m_tolerance.linear_speed.value()
                          : m_tolerance.angular_speed.value())))
            {
                return fail("not_at_start", "arm elsewhere");
            }
        }
        m_player.restart();
        m_planned = true;
    }
    if (!m_planned)
    {
        prepare(robot);
        std::string const& frame = m_frame.empty() ? robot.tool() : m_frame;
        MotionLimits const limits =
            m_limits.velocity.empty() ? limitsOf(joints) : m_limits;
        // Moving (the move before had a zone): the planner turns from the
        // motion of the tool into the line, by an arc.
        MotionState const from = commandedState(joints, allJoints(joints));
        auto motion = planLinearMove(robot, from, frame, m_target, limits);
        if (!motion)
        {
            return fail(detail::codeOf(motion.error()), motion.error());
        }
        m_player.start(motion.take());
        m_planned = true;
    }
    bool const playing = m_player.update(joints, p_dt);
    // The last row of the table is the goal.
    Motion const& motion = m_player.motion();
    std::span<double const> const goal =
        std::span<double const>(motion.positions)
            .last(countSamples(motion) > 0U ? motion.joints : 0U);
    Status const status =
        arrive(playing,
               joints,
               std::span<JointId const>(motion.ids).first(goal.size()),
               goal,
               m_tolerance);
    if (status == Status::RUNNING && m_zone.value() > 0.0 &&
        isInZone(robot, m_link, m_target, m_zone))
    {
        return Status::SUCCESS;
    }
    return status;
}

// -----------------------------------------------------------------------------
void MoveLinearSkill::cancel(RobotContext& p_context)
{
    m_player.stop(p_context.robot.joints());
    m_planned = false;
    m_ticket = 0U;
}

// -----------------------------------------------------------------------------
Status StopSkill::tick(RobotContext& p_context, Seconds /*p_dt*/)
{
    JointSet& joints = p_context.robot.joints();
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        // Once per joint: a hold at each step would follow a joint that
        // falls. Again for a motor that was cut by a fault and works now.
        if (!m_held || !isPositionMode(joints.mode(id)))
        {
            joints.hold(id);
        }
    }
    m_held = true;
    return Status::RUNNING;
}

} // namespace robotik
