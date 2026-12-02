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

#include "RobotIK/Common/Math.hpp"

#include <span>
#include <string_view>

namespace robotik
{

class Robot;
class WorldModel;

// ****************************************************************************
/// Per-tick view handed to skills: the robot API and the beliefs.
///
/// A skill that could read the simulator would work in simulation and fail
/// on the real robot, where nobody knows the true pose of the cube. So the
/// scheduler gives a skill this view and nothing else: what the robot
/// measures and what it believes. A skill cannot tell MuJoCo from hardware.
///
/// It is a plain struct of references, built again at each tick: it is
/// valid during the tick only, and a skill keeps none of it. With several
/// robots, @ref robot is the one the skill drives (@c SkillSpec::robot)
/// and @ref team lets it read the others, never command them.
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
struct RobotContext
{
    /// Joints, sensors, actuators, resources and kinematics.
    Robot& robot;
    /// Beliefs about the objects around the robot.
    WorldModel& world_model;
    /// Robot clock at the start of the tick.
    Seconds time{};
    /// Duration of the tick.
    Seconds dt{};
    /// Every robot of the world, @ref robot included, in world file order:
    /// what they measure of themselves (joints, base, sensors), as a real
    /// cell shares it on its network. Empty for a robot alone. Read only:
    /// a skill commands its own @ref robot, never another one (the
    /// scheduler leases would not see it).
    std::span<Robot const* const> team{};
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

// ----------------------------------------------------------------------------
/// Finds a robot of the team by its entity id, the robot of the context
/// included: an observer of the planner reads the arm that a plan names.
/// @param p_context Context of the tick.
/// @param p_id Robot entity id, often read from a plan or a file.
/// @return The robot, read only, or null when the world has no such robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const* findTeammate(RobotContext const& p_context,
                                        std::string_view p_id);

} // namespace robotik
