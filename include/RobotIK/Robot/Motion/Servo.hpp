// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Servo.hpp
//! Moves the arm toward a target that the skill computes itself at each step: a
//! tray carried by two arms, a tool that turns around a column.
//!
//! When a move has a start and an end known before it begins, plan it instead
//! (@ref robotik::planLinearMove): the limits of the joints are then respected.
//! Here nothing limits the speed: the skill chooses targets close to each other.
//!
//! @par Contract
//! - Expects: a target in the robot base frame; a skill that holds the joints.
//! - Errors: a target out of reach returns false and commands nothing.
//! - Real time: @ref robotik::minimumJerk allocates nothing;
//!   @ref robotik::servoTool returns a new posture from the inverse kinematics,
//!   so it allocates (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

namespace robotik
{

class JointGroup;
class Robot;

// ----------------------------------------------------------------------------
//! How much of a move is done, for a smooth start and a smooth stop: the speed
//! and the acceleration are zero at both ends.
//! @param p_progress Time since the start divided by the duration; clamped
//!   between 0 and 1.
//! @return The fraction of the way, from 0 to 1.
// ----------------------------------------------------------------------------
[[nodiscard]] double minimumJerk(double p_progress) noexcept;

// ----------------------------------------------------------------------------
//! Commands the joints that put the tool at a pose.
//!
//! @code
//! double const done = robotik::minimumJerk(elapsed / duration);
//! robotik::Pose target = start;
//! target.position = start.position + (goal - start.position) * done;
//! if (!robotik::servoTool(p_context.robot, target))
//! {
//!     return fail("no_ik_solution", "the target is out of reach");
//! }
//! @endcode
//! @param p_robot The robot.
//! @param p_target Pose of its tool, in the base frame.
//! @param p_arm The joints to command; null for all of them. Give the group of
//!   the arm when another joint has its own job (the spindle of a drill).
//! @return False when no posture reaches the target; nothing is commanded.
// ----------------------------------------------------------------------------
[[nodiscard]] bool servoTool(Robot& p_robot,
                             Pose const& p_target,
                             JointGroup const* p_arm = nullptr);

} // namespace robotik
