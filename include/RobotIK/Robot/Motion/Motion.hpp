// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Motion.hpp
//! A move of the joints computed in advance: a table of positions, speeds
//! and accelerations at a fixed time step, from the start to the end.
//!
//! Why a table: the control loop must not search, solve nor allocate. A
//! move is planned once, robot at rest or not, before the first step (see
//! @ref robotik::planJointMove); a planning failure arrives before the robot
//! moves. Then each step only reads the table (@ref robotik::sample): a
//! constant time.
//!
//! A @ref robotik::Motion is plain data: copy it, trace it, test it.
//!
//! @par Contract
//! - Promises: @ref robotik::sample gives the start state at 0 and the end
//!   state at the duration and after; between two rows it interpolates with
//!   the speeds (cubic Hermite), so the positions stay smooth.
//! - Expects: a @ref robotik::MotionState given to @ref robotik::sample has
//!   one value per joint (see @ref robotik::restingState).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/JointTypes.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace robotik
{

class JointSet;

//! Time between two rows of the table of a @ref Motion.
inline constexpr Seconds MOTION_STEP{ 0.004 };

// ****************************************************************************
//! Where the joints are, how fast they move and how fast their speed
//! changes, at one time. One value per joint, indexed by @ref JointId, in
//! the unit of each joint (rad or m).
// ****************************************************************************
struct MotionState
{
    std::vector<double> position{};     //!< Positions (rad or m).
    std::vector<double> velocity{};     //!< Speeds (rad/s or m/s).
    std::vector<double> acceleration{}; //!< Accelerations (rad/s² or m/s²).
};

// ----------------------------------------------------------------------------
//! The state a new move starts from when the robot is at rest: the
//! commanded position of each joint (its target in position or track mode,
//! else its measured position), with no speed.
//! @param p_joints Joints of the robot.
//! @return One value per joint.
// ----------------------------------------------------------------------------
[[nodiscard]] MotionState restingState(JointSet const& p_joints);

// ----------------------------------------------------------------------------
//! @ref restingState of some joints only (a group, an arm without its
//! gripper).
//! @param p_joints Joints of the robot.
//! @param p_ids Joints of the move, in the order of the move.
//! @return One value per joint of @p_ids.
// ----------------------------------------------------------------------------
[[nodiscard]] MotionState restingState(JointSet const& p_joints,
                                       std::span<JointId const> p_ids);

// ----------------------------------------------------------------------------
//! The state the joints are commanded to now, speed included: the start of
//! a move that follows another one without a stop (blending). In track
//! mode, the reference position, speed and acceleration; in position mode,
//! the target at rest; else the measured position at rest.
//! @param p_joints Joints of the robot.
//! @param p_ids Joints of the move, in the order of the move.
//! @return One value per joint of @p_ids.
// ----------------------------------------------------------------------------
[[nodiscard]] MotionState commandedState(JointSet const& p_joints,
                                         std::span<JointId const> p_ids);

// ----------------------------------------------------------------------------
//! @return True when no joint of @p_state moves (speed and acceleration
//!   under 1e-6).
// ----------------------------------------------------------------------------
[[nodiscard]] bool isAtRest(MotionState const& p_state);

// ****************************************************************************
//! A planned move: the joint states at a fixed step, start and end
//! included.
//!
//! @code
//! robotik::JointSet const& joints = robot.getJoints();
//! auto motion = robotik::planJointMove(joints, robotik::restingState(joints),
//!                                      goal, robotik::limitsOf(joints));
//! if (motion)
//!     player.start(motion.take()); // see MotionPlayer
//! @endcode
// ****************************************************************************
struct Motion
{
    // ------------------------------------------------------------------------
    //! What the move keeps straight.
    // ------------------------------------------------------------------------
    enum class Kind : std::uint8_t
    {
        //! The joints move together; the tool follows a curve (MoveJ).
        Joint,
        //! The tool follows a straight line (MoveL).
        Linear,
    };

    //! What the move keeps straight.
    Kind kind = Kind::Joint;
    //! Time from the start to the end.
    Seconds duration{ 0.0 };
    //! Time between two rows.
    Seconds step{ MOTION_STEP };
    //! Number of joints: the width of a row.
    std::size_t joints = 0;
    //! The joint of each column: a move drives these joints only, so a
    //! gripper held by another skill keeps its command.
    std::vector<JointId> ids{};
    //! Positions, one row of @ref joints values per step.
    std::vector<double> positions{};
    //! Speeds, same layout.
    std::vector<double> velocities{};
    //! Accelerations, same layout.
    std::vector<double> accelerations{};
};

// ----------------------------------------------------------------------------
//! @return The number of rows of the table: one at least.
// ----------------------------------------------------------------------------
[[nodiscard]] std::size_t countSamples(Motion const& p_motion);

// ----------------------------------------------------------------------------
//! Reads the state of a move at a time, without allocation: call it at each
//! control step.
//! @param p_motion The move.
//! @param p_time Time since the start; clamped to [0, duration].
//! @param[out] p_state Written in place; its vectors are resized only when
//!   they do not have one value per joint.
// ----------------------------------------------------------------------------
void sample(Motion const& p_motion, Seconds p_time, MotionState& p_state);

} // namespace robotik
