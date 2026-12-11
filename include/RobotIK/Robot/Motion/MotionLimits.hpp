// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MotionLimits.hpp
//! How fast a planned move may go: the largest speed, acceleration and jerk
//! of each joint, and a speed scale from 0 to 1.
//!
//! A move is planned in advance under these limits (see
//! @ref robotik::planJointMove). A robot model file (URDF) gives the speed
//! of a joint, never its acceleration nor its jerk (how fast the
//! acceleration changes, see doc/reference/glossary.md). When a limit is
//! missing, @ref robotik::limitsOf derives a cautious value from the speed
//! and lists the joint in @ref robotik::MotionLimits::estimated.
//!
//! @par Contract
//! - Promises: every value of @ref robotik::limitsOf is finite and positive.
//! - Expects: one value per joint, indexed by @ref robotik::JointId, in the
//!   unit of the joint (rad/s, rad/s², rad/s³ or m/s, m/s², m/s³).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/JointTypes.hpp"

#include <vector>

namespace robotik
{

class JointSet;

//! Time for a joint without an acceleration limit to reach its largest
//! speed, and for its acceleration to reach its largest value: it gives the
//! cautious limits of @ref limitsOf.
inline constexpr Seconds DEFAULT_RISE_TIME{ 0.4 };

//! Largest speed of the tool along a straight line (MoveL), by default.
inline constexpr LinearVelocity DEFAULT_TOOL_SPEED{ 0.25 };
//! Largest acceleration of the tool along a straight line, by default.
inline constexpr LinearAcceleration DEFAULT_TOOL_ACCELERATION{ 1.0 };
//! Largest turn rate of the tool along a straight line, by default.
inline constexpr AngularVelocity DEFAULT_TOOL_TURN_RATE{ 1.0 };
//! Largest angular acceleration of the tool along a straight line.
inline constexpr AngularAcceleration DEFAULT_TOOL_TURN_ACCELERATION{ 4.0 };

//! Smallest manipulability on a straight line, by default (see
//! @ref Kinematics::requireManipulability): under it, the posture is too
//! close to a singular one. Its unit mixes metres and radians: tune
//! @ref MotionLimits::min_manipulability for each robot.
inline constexpr double LINE_MANIPULABILITY = 1e-3;

//! Speed of a joint that has no speed limit at all (rad/s or m/s): the
//! same value as the rate limiter of @ref JointSet::moveTo.
inline constexpr double DEFAULT_JOINT_SPEED = 1.0;

// ****************************************************************************
//! The limits under which a move is planned, joint by joint.
//!
//! Why a struct of its own and not @ref JointLimits: a move may go slower
//! than the robot can (@ref speed_scale, the "override" knob of the teach
//! pendant of an industrial robot), and the joints of both kinds are
//! planned together, so the values are plain numbers in the unit of each
//! joint.
//!
//! @code
//! robotik::MotionLimits limits = robotik::limitsOf(robot.getJoints());
//! limits.speed_scale = 0.5; // half speed: the move lasts about twice longer
//! @endcode
// ****************************************************************************
struct MotionLimits
{
    //! Largest speed of each joint (rad/s or m/s).
    std::vector<double> velocity{};
    //! Largest acceleration of each joint (rad/s² or m/s²).
    std::vector<double> acceleration{};
    //! Largest jerk of each joint (rad/s³ or m/s³).
    std::vector<double> jerk{};
    //! Fraction of the limits used, from 0 (excluded) to 1: the speed is
    //! multiplied by it, the acceleration by its square and the jerk by its
    //! cube, so the move keeps its shape and only lasts longer.
    double speed_scale = 1.0;
    //! Largest speed of the tool on a straight line (MoveL). The joints
    //! may make the line slower, never faster.
    LinearVelocity tool_speed{ DEFAULT_TOOL_SPEED };
    //! Largest acceleration of the tool on a straight line.
    LinearAcceleration tool_acceleration{ DEFAULT_TOOL_ACCELERATION };
    //! Largest turn rate of the tool on a straight line.
    AngularVelocity tool_turn_rate{ DEFAULT_TOOL_TURN_RATE };
    //! Largest angular acceleration of the tool on a straight line.
    AngularAcceleration tool_turn_acceleration{
        DEFAULT_TOOL_TURN_ACCELERATION
    };
    //! Smallest manipulability on a straight line (MoveL): a posture under
    //! it is refused as @c singular. Its unit depends on the robot (its
    //! size, its number of joints): the default suits an arm of about one
    //! metre.
    double min_manipulability = LINE_MANIPULABILITY;
    //! Joints whose acceleration or jerk was derived from the speed: the
    //! world file did not give them. A run report can list them.
    std::vector<JointId> estimated{};
};

// ----------------------------------------------------------------------------
//! The limits of the joints of a robot, ready to plan a move.
//!
//! A joint without an acceleration limit reaches its largest speed in
//! @ref DEFAULT_RISE_TIME; without a jerk limit, its largest acceleration in
//! the same time. A joint without a speed limit uses
//! @ref DEFAULT_JOINT_SPEED.
//! @param p_joints Joints of the robot.
//! @param p_speed_scale Fraction of the limits used (see
//!   @ref MotionLimits::speed_scale).
//! @return One finite, positive value per joint and per limit.
// ----------------------------------------------------------------------------
[[nodiscard]] MotionLimits limitsOf(JointSet const& p_joints,
                                    double p_speed_scale = 1.0);

} // namespace robotik
