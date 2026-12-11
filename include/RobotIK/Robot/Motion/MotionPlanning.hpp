// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MotionPlanning.hpp
//! Plans a move of the joints before the robot moves: where it goes and how
//! fast, under the limits of each joint.
//!
//! A move has two parts. The path says where the joints go. The time law
//! (French: loi horaire) says when they are at each point of the path: it
//! starts slowly, speeds up, and stops without a jolt, under the largest
//! speed, acceleration and jerk of each joint. The functions here compute
//! both, once, and give a @ref robotik::Motion that the
//! @ref robotik::MotionPlayer replays (doc/reference/glossary.md: MoveJ,
//! time law, jerk).
//!
//! @par Contract
//! - Promises: a planned move respects the limits it was given (within
//!   0.1 %), and all the joints start and finish together.
//! - Errors: a goal outside the position limits of a joint, a goal of the
//!   wrong size, or limits that are not positive, give a failed
//!   @c Result; nothing moves.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Motion/Motion.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace robotik
{

class JointSet;
class Robot;

//! Largest move of the tool between two points of a straight line: the
//! inverse kinematics runs at each point.
inline constexpr Length LINE_STEP{ 0.001 };
//! Largest turn of the tool between two points of a straight line (0.5°).
inline constexpr Radians LINE_TURN_STEP{ 0.008726646259971648 };
//! Largest change of one joint between two points of a straight line: more
//! means that the arm jumped to another posture (another configuration).
inline constexpr double LINE_JOINT_JUMP = 0.25;

// ****************************************************************************
//! How a joint that turns without limits (a wheel, a continuous joint)
//! reaches its goal in a joint move.
// ****************************************************************************
enum class ContinuousTurn : std::uint8_t
{
    //! The shorter way round: a goal of 2π + 0.1 from 0 turns by 0.1.
    Shorter,
    //! The goal as given: a goal of 2π + 0.1 from 0 turns once and 0.1 more
    //! (to wind a cable, to count turns).
    Exact,
};

// ----------------------------------------------------------------------------
//! Plans a joint move (MoveJ): every joint goes from its start value to its
//! goal value, and all of them arrive at the same time. The tool follows a
//! curve: use it to go from one place to another, not near an object.
//!
//! The start may be in motion (the end of another move): the move then
//! slows down or turns back smoothly. A joint that turns without limits
//! (a wheel) takes the shorter way round, unless @p_turn asks for the exact
//! turn.
//!
//! @code
//! robotik::JointSet const& joints = robot.getJoints();
//! std::vector<double> goal(joints.getPositions().begin(),
//!                          joints.getPositions().end());
//! goal[1] += 0.5; // the shoulder turns by 0.5 rad
//! auto motion = robotik::planJointMove(joints, robotik::restingState(joints),
//!                                      goal, robotik::limitsOf(joints));
//! @endcode
//! @param p_joints Joints of the robot: their kinds and position limits.
//! @param p_from State at the start, one value per joint.
//! @param p_goal Position at the end, one value per joint (rad or m); the
//!   robot stops there.
//! @param p_limits Limits of the move (see @ref limitsOf).
//! @param p_duration If given, the move lasts at least this long (a
//!   waypoint with a time): slower, never faster than the limits allow.
//! @param p_turn How a continuous joint reaches its goal.
//! @return The planned move, or why it cannot be planned.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Motion>
planJointMove(JointSet const& p_joints,
              MotionState const& p_from,
              std::span<double const> p_goal,
              MotionLimits const& p_limits,
              std::optional<Seconds> p_duration = std::nullopt,
              ContinuousTurn p_turn = ContinuousTurn::Shorter);

// ----------------------------------------------------------------------------
//! @ref planJointMove of some joints only: the others are not commanded.
//! @param p_joints Joints of the robot.
//! @param p_ids Joints of the move, without repeat.
//! @param p_from State at the start, one value per joint of @p_ids (see
//!   @ref restingState).
//! @param p_goal Position at the end, one value per joint of @p_ids.
//! @param p_limits Limits of every joint of the robot (see @ref limitsOf).
//! @param p_duration If given, the move lasts at least this long.
//! @param p_turn How a continuous joint reaches its goal.
//! @return The planned move, or why it cannot be planned.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Motion>
planJointMove(JointSet const& p_joints,
              std::span<JointId const> p_ids,
              MotionState const& p_from,
              std::span<double const> p_goal,
              MotionLimits const& p_limits,
              std::optional<Seconds> p_duration = std::nullopt,
              ContinuousTurn p_turn = ContinuousTurn::Shorter);

// ----------------------------------------------------------------------------
//! Plans a straight line of a link of the robot (MoveL): its position
//! follows the segment to the goal, its rotation turns the shorter way.
//! For the last centimetres near an object: approach, grasp, stroke.
//!
//! The whole line is computed before the robot moves: the inverse
//! kinematics at each millimetre (and each half degree), each answer
//! starting from the one before, so the arm keeps its posture. Then the
//! time law along the line, under the speed and acceleration of the tool
//! (@ref MotionLimits::tool_speed); where a joint would be too fast (near a
//! singular posture), the whole line is slowed down, not refused. The
//! table of the move holds joint values: the control loop solves nothing.
//!
//! The joints that do not move on the line (a gripper) are not part of the
//! move.
//!
//! Blending: when the joints still move at the start (the move before had
//! a zone), the link does not stop. It follows an arc of a circle tangent
//! to its motion, then the straight line to the goal, and the time law
//! starts at its speed. The radius is the tightest turn at this speed
//! under @ref MotionLimits::tool_acceleration (speed² / acceleration).
//! Such a start is refused (@c moving_start) when the link goes faster than
//! @ref MotionLimits::tool_speed, when the goal is behind it or too close
//! for the arc, or when the joints cannot follow the arc at this speed.
//!
//! @code
//! robotik::JointSet const& joints = robot.getJoints();
//! robotik::Pose goal = robot.requireFramePose(robot.getTool());
//! goal.position.z -= 0.05; // 5 cm straight down
//! auto motion = robotik::planLinearMove(robot, robotik::restingState(joints),
//!                                       robot.getTool(), goal,
//!                                       robotik::limitsOf(joints));
//! @endcode
//! @param p_robot The robot: its kinematics and joints.
//! @param p_from State at the start, one value per joint: at rest, or the
//!   commanded state of a move that ends in its zone (@ref commandedState).
//! @param p_frame Link that follows the line (the tool frame).
//! @param p_goal Pose of the link at the end, in the robot base frame.
//! @param p_limits Limits of the joints and of the tool.
//! @param p_duration If given, the line lasts at least this long.
//! @return The planned move, or why the line cannot be done; the message
//!   starts with a code: @c no_ik_solution (a point is out of reach),
//!   @c configuration_change (the arm would jump to another posture),
//!   @c singular (a posture too close to a singular one), @c joint_limit
//!   (a point is outside the position limits), @c moving_start (a blend
//!   that cannot be done, see above).
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Motion>
planLinearMove(Robot const& p_robot,
               MotionState const& p_from,
               std::string const& p_frame,
               Pose const& p_goal,
               MotionLimits const& p_limits,
               std::optional<Seconds> p_duration = std::nullopt);

} // namespace robotik
