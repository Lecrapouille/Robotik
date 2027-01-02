// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MotionSkills.hpp
//! Provides ready-to-use actions for moving robot joints or a tool, returning
//! home, and stopping.
//!
//! Find the joint numbers on the first update after @ref robotik::Skill::reset.
//! Later updates use those numbers to access @ref robotik::JointSet directly.
//! Cancelling a move holds the joints at their current positions.
//!
//! Why the search on the first update: a skill is built from joint names,
//! without a robot; it meets its robot in the first update, and finds each
//! name once there rather than at every step (the rules of
//! doc/architecture/13-fast-data.md). Use these skills rather than writing a
//! move by hand: they hold the arm when cancelled, which a hand-written skill
//! often forgets.
//!
//! @par Contract
//! - Promises: a cancelled motion holds the joints where they are.
//! - Expects: joint names exist in the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Motion/JointMover.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <string>
#include <type_traits>
#include <variant>
#include <vector>

namespace robotik
{

//! Fraction of the joint limits a motion skill uses (see
//! @ref MotionLimits::speed_scale): the whole limits.
inline constexpr double SKILL_SPEED_SCALE = 1.0;

// ****************************************************************************
//! Moves the joints of a group (all joints by default) to their home.
//!
//! The home of a joint is set by the world file (@c home:) or by
//! @ref JointSet::home. The move is a joint move (MoveJ) planned at the
//! first tick under the speed, acceleration and jerk limits of each joint, then
//! played (@ref JointMover): all the joints start and stop together, without a
//! jolt.
//!
//! @code
//! scheduler.add<robotik::HomeSkill>(
//!     { .name = "Home" }, "arm");
//! @endcode
// ****************************************************************************
class HomeSkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_group @ref JointGroup name; empty for every joint.
    //! @param p_tolerance Arrival thresholds for both kinds of joint.
    // -------------------------------------------------------------------------
    explicit HomeSkill(std::string p_group = {},
                       JointTolerance p_tolerance = {});

    //! The actuators of the joints that it moves.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the joints of the group.
    void prepare(Robot const& p_robot) override;
    //! Plans again at the next tick.
    void reset() override;
    //! Commands the home positions; succeeds when every joint is there.
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Holds the joints where they are.
    void cancel(RobotContext& p_context) override;

private:

    //! Joint group name; empty for every joint.
    std::string m_group;
    //! Largest error to call a joint reached.
    JointTolerance m_tolerance;
    //! Moves the joints of the group; no joint until @ref prepare.
    JointMover m_mover;
    //! Home of each joint.
    std::vector<double> m_goals;
    //! The move of this run is planned.
    bool m_started = false;
};

// ****************************************************************************
//! Drives several joints at once; succeeds when all are reached.
//!
//! A joint move (MoveJ): planned at the first tick after a new target,
//! under the limits of each joint, all the joints arriving together. A new
//! target while the joints move starts from their current speed. A target
//! outside the position limits fails with the code @c joint_limit.
//!
//! @code
//! using namespace robotik::literals;
//! scheduler.add<robotik::MoveJointsSkill>(
//!     { .name = "Ready" },
//!     robotik::JointPosture{ .angles = { { "joint1", 0.0_rad },
//!                                        { "joint2", 0.6_rad } } });
//! @endcode
// ****************************************************************************
class MoveJointsSkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_targets Target of each joint: angles for the joints that
    //!   turn, lengths for those that slide. A name in the wrong table
    //!   fails the skill with the code @c wrong_unit.
    //! @param p_tolerance Arrival thresholds for both kinds of joint.
    // -------------------------------------------------------------------------
    explicit MoveJointsSkill(JointPosture p_targets,
                             JointTolerance p_tolerance = {});

    //! Replaces the targets, and finds their joints again at the next tick.
    void setTargets(JointPosture p_targets);

    // -------------------------------------------------------------------------
    //! Gives another position to one of the joints, without a search nor an
    //! allocation when the next move starts.
    //! @param p_joint Name of a joint of the targets.
    //! @param p_target Its new position, used from the next tick.
    //! @return False when this joint is not in the targets with this unit:
    //!   nothing changed, see @ref setTargets.
    // -------------------------------------------------------------------------
    bool changeTarget(std::string const& p_joint, Radians p_target);
    //! @copydoc changeTarget(std::string const&, Radians)
    bool changeTarget(std::string const& p_joint, Length p_target);

    //! The actuators of the joints that it moves.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the joints by name.
    void prepare(Robot const& p_robot) override;
    //! Plans again at the next tick.
    void reset() override;
    //! Commands the targets; succeeds when every joint is reached.
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Holds the joints where they are.
    void cancel(RobotContext& p_context) override;

private:

    //! Joint name to target position.
    JointPosture m_targets;
    //! Largest error to call a joint reached.
    JointTolerance m_tolerance;
    //! Finds the joints of the targets and checks their units.
    //! @return Why it cannot; an empty code when they are found.
    SkillFailure bind(JointSet const& p_joints);

    //! Moves the joints of the targets.
    JointMover m_mover;
    //! Target of each joint, in the order of the two tables of targets.
    std::vector<double> m_goals;
    //! @ref m_mover has the joints of the targets.
    bool m_bound = false;
    //! The move to the targets is planned.
    bool m_started = false;
};

// ****************************************************************************
//! Drives one joint to a position.
//!
//! @code
//! auto const id = scheduler.add<robotik::MoveJointSkill>(
//!     { .name = "Raise" },
//!     "joint2", robotik::Radians(0.5));
//! static_cast<robotik::MoveJointSkill&>(scheduler.skill(id)).setGoal(robotik::Radians(0.8));
//! scheduler.request(id);
//! @endcode
// ****************************************************************************
class MoveJointSkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_joint Joint name.
    //! @param p_target Target angle.
    //! @param p_tolerance Largest angular error at arrival.
    //! @param p_speed Largest turn rate at arrival.
    // -------------------------------------------------------------------------
    MoveJointSkill(std::string p_joint,
                   Radians p_target,
                   Radians p_tolerance = Radians(0.01),
                   AngularVelocity p_speed = AngularVelocity(SETTLED_SPEED));

    //! Drives a sliding joint; distances and speeds are linear.
    MoveJointSkill(std::string p_joint,
                   Length p_target,
                   Length p_tolerance = Length(0.01),
                   LinearVelocity p_speed = LinearVelocity(SETTLED_SPEED));

    // -------------------------------------------------------------------------
    //! Same, for a joint that the program has already: no name to write, and the
    //! compiler checks the unit.
    //! @code
    //! skills.add<robotik::MoveJointSkill>(
    //!     { .name = "Raise" }, arm.shoulder(), 0.5_rad);
    //! @endcode
    //! @param p_joint The joint. The scheduler refuses the skill (@c
    //!   std::logic_error) if it is a joint of another robot than the one of the
    //!   skill, even with the same name.
    //! @param p_target Its position at the end.
    // -------------------------------------------------------------------------
    template <class Position>
    MoveJointSkill(Axis<Position> const& p_joint,
                   std::type_identity_t<Position> p_target)
        : MoveJointSkill(p_joint.name(), p_target)
    {
        m_joint = p_joint.handle();
    }

    // -------------------------------------------------------------------------
    //! Changes the target, used from the next tick. Allocates nothing for a
    //! target of the same unit.
    //! @param p_target Target position (rad or m).
    // -------------------------------------------------------------------------
    void setGoal(Radians p_target);
    //! Changes a sliding joint target; a turning joint fails with wrong_unit.
    void setGoal(Length p_target);

    //! The actuators of the joints that it moves.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the joint by name.
    void prepare(Robot const& p_robot) override;
    //! Plans again at the next tick.
    void reset() override;
    //! Commands the target; succeeds once it is reached.
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Holds the joint where it is.
    void cancel(RobotContext& p_context) override;

private:

    //! Joint name.
    std::string m_name;
    //! The joint, when the program gave it: it says which robot it is of.
    std::variant<std::monostate, Revolute, Prismatic> m_joint;
    //! One target, driven by the group implementation.
    MoveJointsSkill m_move;
};

// ****************************************************************************
//! Moves a frame to a pose in the robot base frame (IK once per goal).
//!
//! The motion is a joint move (MoveJ): the frame reaches the pose, but does
//! not follow a straight line, and nothing on the way is avoided. Use it inside
//! your own skills to reach a pose computed from the beliefs (above an
//! object, at a drop point); the inverse kinematics run once per goal, not
//! at each tick. The skill fails when the pose has no solution.
//!
//! @code
//! robotik::Pose target;
//! target.position = robotik::Vector3(0.4, 0.0, 0.3);
//! target.rotation = robotik::Quaternion::fromRpy(Radians(3.1416), Radians(0.0), Radians(0.0));
//! scheduler.add<robotik::MoveTCPSkill>(
//!     { .name = "Above" }, "", target);
//! @endcode
// ****************************************************************************
class MoveTCPSkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_frame Link to move; empty for the robot tool frame.
    //! @param p_target Pose of the frame in the robot base frame.
    //! @param p_tolerance Arrival thresholds for both kinds of joint.
    // -------------------------------------------------------------------------
    explicit MoveTCPSkill(std::string p_frame = {},
                          Pose const& p_target = {},
                          JointTolerance p_tolerance = {});

    // -------------------------------------------------------------------------
    //! Sets a new goal, planned at the next tick.
    //! @param p_target Pose of the frame in the robot base frame.
    // -------------------------------------------------------------------------
    void setGoal(Pose const& p_target);

    // -------------------------------------------------------------------------
    //! Sets the largest joint speed to call the pose reached (see
    //! @ref JointSet::hasReached). Infinity passes through a waypoint of a
    //! path without stopping; the last waypoint keeps @ref SETTLED_SPEED.
    //! @param p_angular Largest turn rate to count a joint as settled.
    //! @param p_linear Largest linear speed to count a joint as settled.
    // -------------------------------------------------------------------------
    void setSettlingSpeed(AngularVelocity p_angular, LinearVelocity p_linear)
    {
        m_tolerance.angular_speed = p_angular;
        m_tolerance.linear_speed = p_linear;
    }

    // -------------------------------------------------------------------------
    //! Lets the move end before its goal, without a stop (blending): the
    //! skill succeeds once the frame is within @p_zone of the goal, the
    //! joints still moving. The next joint move starts from their speed and
    //! cuts the corner. Zero (the default) stops exactly at the goal. A
    //! straight line next is refused (@c moving_start) when the tool goes
    //! faster than the line allows, which a joint move usually does.
    //! @param p_zone Distance to the goal, like the zone of an industrial
    //!   robot (FANUC @c CNT, ABB @c zone, KUKA @c C_DIS).
    // -------------------------------------------------------------------------
    void setZone(Length p_zone)
    {
        m_zone = p_zone;
    }

    //! The actuators of the joints that it moves.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the link and the joints that move it.
    void prepare(Robot const& p_robot) override;
    //! Asks for a new IK solution.
    void reset() override;
    //! Solves IK once, then drives the joints; fails if IK does not converge.
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Holds the joints where they are.
    void cancel(RobotContext& p_context) override;

private:

    //! Link to move; empty for the tool frame.
    std::string m_frame;
    //! Goal pose in the robot base frame.
    Pose m_target;
    //! Largest joint error to call the pose reached.
    JointTolerance m_tolerance;
    //! The link, found once.
    LinkRef m_link;
    //! Its index in the kinematic model.
    std::size_t m_frame_index = 0U;
    //! Solution of the inverse kinematics, in the order of the model.
    std::vector<double> m_solution;
    //! Target of each joint of @ref m_mover.
    std::vector<double> m_goals;
    //! Distance to the goal where the move may end (0: exact stop).
    Length m_zone{ 0.0 };
    //! Moves the joints between the base and the frame.
    JointMover m_mover;
    //! @ref m_link and the joints are found.
    bool m_bound = false;
    //! The move to @ref m_target is planned.
    bool m_planned = false;
};

// ****************************************************************************
//! Moves a frame along a straight line to a pose in the robot base frame
//! (MoveL): for the last centimetres near an object, where a curve could
//! hit it (approach, grasp, insertion, a stroke).
//!
//! The whole line is planned first, because it starts where the robot is. This
//! is much longer than a control period. Who does it:
//! - on a real robot, the @ref LinePlanner of the mission, in another thread
//!   (@c RobotContext::planner). The arm waits at rest, and no step plans nor
//!   allocates. The goal may come from a camera: nothing is known before.
//! - in a simulation, the first tick, so that a run stays the same.
//! - your program, with @ref plan, when it knows where the line starts: the run
//!   then starts at once.
//! The plan (@ref planLinearMove) is the inverse kinematics at each millimetre, then a
//! time law under the speed of the tool and of each joint. A line that
//! cannot be done fails before the arm moves, with the code of the reason:
//! @c no_ik_solution, @c configuration_change (the arm would jump to another
//! posture), @c singular (a posture too close to a singular one) or
//! @c joint_limit. Nothing on the way is avoided.
//!
//! @code
//! robotik::Pose goal = robot.requireFramePose(robot.tool());
//! goal.position.z -= 0.05; // 5 cm straight down onto the object
//! scheduler.add<robotik::MoveLinearSkill>(
//!     { .name = "Descend" }, "", goal);
//! @endcode
//! With the calculation before the movement:
//! @code
//! robotik::MoveLinearSkill& line =
//!     static_cast<robotik::MoveLinearSkill&>(scheduler.skill(id));
//! robotik::require(line.plan(robot, above)); // above: where the line starts
//! @endcode
// ****************************************************************************
class MoveLinearSkill final: public Skill
{
public:

    // -------------------------------------------------------------------------
    //! @param p_frame Link to move; empty for the robot tool frame.
    //! @param p_target Pose of the frame at the end, in the robot base frame.
    //! @param p_limits Limits of the move; empty (no joint value) for the
    //!   limits of the robot (@ref limitsOf) at the first tick.
    //! @param p_tolerance Arrival thresholds for both kinds of joint.
    // -------------------------------------------------------------------------
    explicit MoveLinearSkill(std::string p_frame = {},
                             Pose const& p_target = {},
                             MotionLimits p_limits = {},
                             JointTolerance p_tolerance = {});

    // -------------------------------------------------------------------------
    //! Sets a new goal, planned at the next tick.
    //! @param p_target Pose of the frame in the robot base frame.
    // -------------------------------------------------------------------------
    void setGoal(Pose const& p_target);

    // -------------------------------------------------------------------------
    //! Plans the line now, from a posture at rest. Each run then plays this
    //! line. It takes long and allocates: call it in the setup or between two
    //! steps without a deadline, not in a skill. Not while the line is played.
    //!
    //! From the first call on, this skill never plans in a step. A run fails
    //! before the arm moves, without an allocation, with the code
    //! @c not_at_start when the arm is not at this posture, and @c not_planned
    //! after @ref setGoal, or after a plan that failed: call @ref plan again.
    //! With a planner in the context, a new goal goes to this planner instead.
    //! @param p_robot The robot.
    //! @param p_from Where the line starts. A joint that is not there starts
    //!   where it is commanded now; empty for the whole posture of now.
    //! @return Nothing, or why the line cannot be done (@ref planLinearMove).
    //!   The line planned before is then forgotten.
    // -------------------------------------------------------------------------
    Result<void> plan(Robot const& p_robot, JointPosture const& p_from = {});

    // -------------------------------------------------------------------------
    //! Lets the line end before its goal, without a stop (see
    //! @ref MoveTCPSkill::setZone): a joint move next cuts the corner, a
    //! straight line next turns into it by an arc (see @ref planLinearMove).
    //! @param p_zone Distance to the goal; zero for an exact stop.
    // -------------------------------------------------------------------------
    void setZone(Length p_zone)
    {
        m_zone = p_zone;
    }

    //! The actuators of the joints that it moves.
    [[nodiscard]] std::vector<ResourceRequirement>
    needs(Robot const& p_robot) const override;
    //! Finds the link, and takes the memory of a move.
    void prepare(Robot const& p_robot) override;
    //! Starts again at the next tick: the line of @ref plan, or a new one.
    void reset() override;
    //! Plays the line of @ref plan. Without this call, asks the planner of the
    //! context and waits, or plans the line in this tick when there is none.
    //! Fails with the code of @ref planLinearMove if the line cannot be done.
    Status tick(RobotContext& p_context, Seconds p_dt) override;
    //! Holds the joints where they are.
    void cancel(RobotContext& p_context) override;

private:

    //! Brings the joints to rest, asks @p p_planner for the line, and waits.
    //! @return @c SUCCESS when the player has the line.
    [[nodiscard]] Status await(Robot const& p_robot, LinePlanner& p_planner);
    //! @return True when the joints are commanded to the first row of the line
    //!   that the player has.
    [[nodiscard]] bool isAtFirstRow(JointSet const& p_joints) const;

    //! Link to move; empty for the tool frame.
    std::string m_frame;
    //! Goal pose in the robot base frame.
    Pose m_target;
    //! Limits of the move (empty: those of the robot).
    MotionLimits m_limits;
    //! Largest joint error to call the pose reached.
    JointTolerance m_tolerance;
    //! Plays the planned line.
    MotionPlayer m_player;
    //! Distance to the goal where the line may end (0: exact stop).
    Length m_zone{ 0.0 };
    //! The link, found once.
    LinkRef m_link;
    //! Position of every joint at the start of the line of @ref plan; empty
    //! without it.
    std::vector<double> m_start;
    //! Index of the link in the kinematic model.
    std::size_t m_frame_index = 0U;
    //! Question asked to the planner of the context; 0 for none.
    std::uint32_t m_ticket = 0U;
    //! @ref prepare was called.
    bool m_prepared = false;
    //! @ref plan was called: no step plans any more.
    bool m_ahead = false;
    //! The line is planned, and this run plays it.
    bool m_planned = false;
};

// ****************************************************************************
//! Holds every joint until cancelled. Give it the highest priority and all
//! motion resources: it preempts whatever moves. The robot stays where it is;
//! it does not go home by itself (TODO in StandardSkills.cpp).
//!
//! @code
//! scheduler.add<robotik::StopSkill>(
//!     { .name = "Stop",
//!       .priority = robotik::priority::STOP, .urgent = true });
//! @endcode
// ****************************************************************************
class StopSkill final: public Skill
{
public:

    //! Holds again at the next tick.
    void reset() override
    {
        m_held = false;
    }

    //! Holds every joint once, then keeps running. A joint that lost its
    //! motor during the stop is held again when the motor is back.
    Status tick(RobotContext& p_context, Seconds p_dt) override;

private:

    //! The joints are held.
    bool m_held = false;
};

} // namespace robotik
