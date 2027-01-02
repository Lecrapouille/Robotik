// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Context.hpp
//! Gives what decides the beliefs, the time, the robots and the devices of
//! the cell, for one tick. There is no ground truth and no simulator in it,
//! so the same decision code runs on a real robot.
//!
//! Two views, one in the other:
//! - @ref robotik::CellContext, for what decides for the whole cell (the
//!   planner, the conditions of a tree, a skill that drives no robot): no
//!   robot is chosen for it.
//! - @ref robotik::RobotContext, for a skill of one robot: the cell context
//!   plus the robot it drives. It is the only door of a skill to the world.
//!
//! A cell is the place where robots work together and share their beliefs:
//! a robotic cell of a factory.
//!
//! @par Contract
//! - Promises: the beliefs, the time, the robots (read only, except the
//!   robot of a @ref robotik::RobotContext), the devices of the cell; no
//!   ground truth.
//! - Expects: a reader keeps nothing of it after the tick.
//! - Errors: @ref robotik::onlyRobot and @ref robotik::requireRobot throw
//!   @c std::logic_error: a mistake in the code.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <span>
#include <string>
#include <string_view>

namespace robotik
{

class Robot;
class Beliefs;
class LinePlanner;

// ****************************************************************************
//! Where the positions of the beliefs are written (scenario
//! @c perception.frame).
//!
//! A robot arm on a fixed base writes them in its base frame, where its
//! kinematics work. A robot that walks or rolls cannot: a cup seen 1 m
//! ahead stays 1 m ahead in the base frame while the robot walks to it. It
//! writes them in the world frame, as it believes it from its estimated
//! base (@c localization), and the cup stays where it was seen.
// ****************************************************************************
enum class BeliefFrame
{
    //! The base frame of a robot alone; the world frame with several robots.
    Robot,
    //! The world frame, always.
    World
};

//! Entity ids given to an observer, a rule or a skill: the arguments of
//! @c (inside ball box), in the order of the PDDL parameters.
using Args = std::span<std::string const>;

// ****************************************************************************
//! Per-tick view of a cell, without a robot: what the planner, the observers
//! of the planner, the conditions of a tree and the skills of the cell read.
//!
//! Before it, the planner read the context of the first robot, so a plan
//! of two arms depended on the order of the world file. A cell context
//! names no robot: a reader that needs one asks for it by id
//! (@ref requireRobot), or asks for the only one (@ref onlyRobot), which
//! throws when the cell has several.
//!
//! @ref devices is the cell itself as a robot without joints: the devices
//! fixed to the world (a camera above the table, a conveyor motor). Their
//! resources are @c cell.<device>.
//!
//! @code
//! // (at_home ?robot): is this robot near the origin?
//! domain.observe(
//!     "at_home",
//!     [](robotik::CellContext const& p_context, robotik::Args p_args)
//!     {
//!         robotik::Robot const& robot =
//!             robotik::requireRobot(p_context, p_args[0]);
//!         return robot.base().pose.position.length() < 0.1;
//!     });
//! @endcode
// ****************************************************************************
struct CellContext
{
    //! Beliefs about the objects of the cell, one store for every robot.
    Beliefs& beliefs;
    //! Clock of the cell at the start of the tick.
    Seconds time{};
    //! Duration of the tick.
    Seconds dt{};
    //! Every robot of the cell, in world file order: what they measure of
    //! themselves (joints, base, sensors), as a real cell shares it on its
    //! network. Read only: a skill commands its own robot, never another
    //! one (the scheduler leases would not see it).
    std::span<Robot const* const> robots{};
    //! The devices fixed to the cell (world file @c cell:), as a robot
    //! without joints; null when the world gives none. A skill of the cell
    //! commands its actuators; any skill reads its sensors.
    Robot* devices = nullptr;
    //! Id of the cell (the @c id: of the world file).
    std::string_view id{};
    //! The hour at the start of the tick, as the time since midnight
    //! (@c Clock::timeOfDay): compare it with an hour of a file
    //! (@c parseTimeOfDay("10:00")), never with @c std::chrono.
    Seconds time_of_day{};
    //! Where the positions of @ref beliefs are written; read it with
    //! @ref isInBaseFrame. Last, so that a context written in order keeps
    //! its fields.
    BeliefFrame belief_frame = BeliefFrame::Robot;
};

// ----------------------------------------------------------------------------
//! @return true when the beliefs are in the base frame of the only robot of
//! the cell (@ref BeliefFrame::Robot with one robot or none), false when they
//! are in the world frame (several robots, or @ref BeliefFrame::World).
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool isInBaseFrame(CellContext const& p_context) noexcept
{
    return p_context.belief_frame == BeliefFrame::Robot &&
           p_context.robots.size() <= 1U;
}

// ----------------------------------------------------------------------------
//! Finds a robot of the cell by its entity id: an observer of the planner
//! reads the arm that a plan names.
//! @param p_context Context of the tick.
//! @param p_id Robot entity id, often read from a plan or a file.
//! @return The robot, read only, or null when the cell has no such robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const* findRobot(CellContext const& p_context,
                                     std::string_view p_id);

// ----------------------------------------------------------------------------
//! Finds a robot of the cell by an id written in C++.
//! @param p_context Context of the tick.
//! @param p_id Robot entity id.
//! @return The robot, read only.
//! @throws std::logic_error when the cell has no such robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const& requireRobot(CellContext const& p_context,
                                        std::string_view p_id);

// ----------------------------------------------------------------------------
//! The robot of a cell that has one: an observer of a demo with one arm.
//! @param p_context Context of the tick.
//! @return The robot, read only.
//! @throws std::logic_error when the cell has no robot or several: name
//!   one with @ref requireRobot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const& onlyRobot(CellContext const& p_context);

// ****************************************************************************
//! Per-tick view handed to skills: the robot API and the beliefs.
//!
//! A skill that could read the simulator would work in simulation and fail
//! on the real robot, where nobody knows the true pose of the cube. So the
//! scheduler gives a skill this view and nothing else: what the robot
//! measures and what it believes. A skill cannot tell MuJoCo from hardware.
//!
//! It is the @ref CellContext of the cell (beliefs, time, the other
//! robots, the devices of the cell) plus @ref robot, the robot the skill
//! drives (@c SkillSpec::robot). It is a plain struct of references, built
//! again at each tick: it is valid during the tick only, and a skill keeps
//! none of it.
//!
//! @code
//! Status Reach::tick(RobotContext& p_context, Seconds)
//! {
//!     WorldObject const* box = p_context.beliefs.find("box");
//!     if (box == nullptr)
//!         return Status::FAILURE;
//!     auto const q = p_context.robot.inverseKinematics("tool", target(*box));
//!     // ... command p_context.robot.joints() toward q
//!     return Status::RUNNING;
//! }
//! @endcode
// ****************************************************************************
struct RobotContext: CellContext
{
    //! Joints, sensors, actuators, resources and kinematics of the robot
    //! the skill drives.
    Robot& robot;
    //! Calculates the straight lines of this robot outside the control loop.
    //! The mission gives it for a real robot. Null in a simulation, where the
    //! time waits for a long step and a run stays the same: a skill then
    //! calculates in its tick.
    LinePlanner* planner = nullptr;
};

// ----------------------------------------------------------------------------
//! Puts a belief in the base frame of the robot of the context, where its
//! kinematics work (@c Robot::inverseKinematics). When the beliefs are in
//! that base frame (@ref isInBaseFrame), the point is given back. When they
//! are in the world frame (several robots, or @ref BeliefFrame::World), the
//! point is moved by the estimated base, never the true one.
//! @code
//! robotik::Vector3 const at = robotik::toBase(p_context, cube->position);
//! @endcode
//! @param p_context Context of the tick.
//! @param p_belief A position read in @c RobotContext::beliefs.
//! @return The same point in the base frame of @c RobotContext::robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Vector3 toBase(RobotContext const& p_context,
                             Vector3 const& p_belief);

} // namespace robotik
