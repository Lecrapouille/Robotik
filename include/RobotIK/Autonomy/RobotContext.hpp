// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file RobotContext.hpp
/// Gives a skill the robot, its estimates of the world, and the time for the
/// current update.
///
/// It is the only door of a skill to the world. There is no simulator in it,
/// so the same skill can run on a real robot.
///
/// @par Contract
/// - Promises: the robot, the beliefs, the time; no ground truth.
/// - Expects: a skill keeps nothing of it after the tick.
#pragma once

#include "RobotIK/Autonomy/CellContext.hpp"

namespace robotik
{

// ****************************************************************************
/// Per-tick view handed to skills: the robot API and the beliefs.
///
/// A skill that could read the simulator would work in simulation and fail
/// on the real robot, where nobody knows the true pose of the cube. So the
/// scheduler gives a skill this view and nothing else: what the robot
/// measures and what it believes. A skill cannot tell MuJoCo from hardware.
///
/// It is the @ref CellContext of the cell (beliefs, time, the other
/// robots, the devices of the cell) plus @ref robot, the robot the skill
/// drives (@c SkillSpec::robot). It is a plain struct of references, built
/// again at each tick: it is valid during the tick only, and a skill keeps
/// none of it.
///
/// @code
/// Status Reach::tick(RobotContext& p_context, Seconds)
/// {
///     WorldObject const* box = p_context.world_model.find("box");
///     if (box == nullptr)
///         return Status::FAILURE;
///     auto const q = p_context.robot.inverseKinematics("tool", target(*box));
///     // ... command p_context.robot.getJoints() toward q
///     return Status::RUNNING;
/// }
/// @endcode
// ****************************************************************************
struct RobotContext: CellContext
{
    /// Joints, sensors, actuators, resources and kinematics of the robot
    /// the skill drives.
    Robot& robot;
};

// ----------------------------------------------------------------------------
/// Puts a belief in the base frame of the robot of the context, where its
/// kinematics work (@c Robot::inverseKinematics). A robot alone keeps its
/// beliefs in its base frame: the point is given back. With several robots
/// the beliefs are in the world frame (@c Mission::beliefFrame): the point
/// is moved by the estimated base, never the true one.
/// @code
/// robotik::Vector3 const at = robotik::toBase(p_context, cube->position);
/// @endcode
/// @param p_context Context of the tick.
/// @param p_belief A position read in @c RobotContext::world_model.
/// @return The same point in the base frame of @c RobotContext::robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Vector3 toBase(RobotContext const& p_context,
                             Vector3 const& p_belief);

} // namespace robotik
