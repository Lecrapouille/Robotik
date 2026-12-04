// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file CellContext.hpp
/// Gives what decides for the whole cell (the planner, the conditions of a
/// tree, a skill that drives no robot) the beliefs, the time, the robots
/// and the devices fixed to the cell, with no robot chosen for it.
///
/// A cell is the place where robots work together and share their
/// beliefs: a robotic cell of a factory. Its robots are in @ref
/// CellContext::team; a skill of one robot gets a @ref RobotContext, which
/// is a cell context plus the robot it drives.
///
/// @par Contract
/// - Promises: the beliefs, the time, the robots (read only), the devices
///   of the cell; no ground truth.
/// - Expects: a reader keeps nothing of it after the tick.
/// - Errors: @ref onlyRobot and @ref requireTeammate throw
///   @c std::logic_error: a mistake in the code.
#pragma once

#include "RobotIK/Common/Math.hpp"

#include <span>
#include <string_view>

namespace robotik
{

class Robot;
class WorldModel;

// ****************************************************************************
/// Per-tick view of a cell, without a robot: what the planner, the observers
/// of the planner, the conditions of a tree and the skills of the cell read.
///
/// Before it, the planner read the context of the first robot, so a plan
/// of two arms depended on the order of the world file. A cell context
/// names no robot: a reader that needs one asks for it by id
/// (@ref requireTeammate), or asks for the only one (@ref onlyRobot), which
/// throws when the cell has several.
///
/// @ref devices is the cell itself as a robot without joints: the devices
/// fixed to the world (a camera above the table, a conveyor motor). Their
/// resources are @c cell.<device>.
///
/// @code
/// // demos/DualArm/src/TrayLogic.cpp: (holding ?arm ?tray)
/// domain.observe(
///     "holding",
///     [](robotik::CellContext const& p_context, robotik::Args p_args)
///     {
///         robotik::Robot const* arm =
///             robotik::findTeammate(p_context, p_args[0]);
///         return arm == nullptr
///                    ? robotik::Truth::Unknown
///                    : robotik::truth(heldObject(*arm) == p_args[1]);
///     });
/// @endcode
// ****************************************************************************
struct CellContext
{
    /// Beliefs about the objects of the cell, one store for every robot.
    WorldModel& world_model;
    /// Clock of the cell at the start of the tick.
    Seconds time{};
    /// Duration of the tick.
    Seconds dt{};
    /// Every robot of the cell, in world file order: what they measure of
    /// themselves (joints, base, sensors), as a real cell shares it on its
    /// network. Read only: a skill commands its own robot, never another
    /// one (the scheduler leases would not see it).
    std::span<Robot const* const> team{};
    /// The devices fixed to the cell (world file @c cell:), as a robot
    /// without joints; null when the world gives none. A skill of the cell
    /// commands its actuators; any skill reads its sensors.
    Robot* devices = nullptr;
    /// Id of the cell (the @c id: of the world file).
    std::string_view id{};
    /// The hour at the start of the tick, as the time since midnight
    /// (@c Clock::getTimeOfDay): compare it with an hour of a file
    /// (@c parseTimeOfDay("10:00")), never with @c std::chrono. Last, so
    /// that a context written in order keeps its fields.
    Seconds time_of_day{};
};

// ----------------------------------------------------------------------------
/// Finds a robot of the cell by its entity id: an observer of the planner
/// reads the arm that a plan names.
/// @param p_context Context of the tick.
/// @param p_id Robot entity id, often read from a plan or a file.
/// @return The robot, read only, or null when the cell has no such robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const* findTeammate(CellContext const& p_context,
                                        std::string_view p_id);

// ----------------------------------------------------------------------------
/// Finds a robot of the cell by an id written in C++.
/// @param p_context Context of the tick.
/// @param p_id Robot entity id.
/// @return The robot, read only.
/// @throws std::logic_error when the cell has no such robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const& requireTeammate(CellContext const& p_context,
                                           std::string_view p_id);

// ----------------------------------------------------------------------------
/// The robot of a cell that has one: an observer of a demo with one arm.
/// @param p_context Context of the tick.
/// @return The robot, read only.
/// @throws std::logic_error when the cell has no robot or several: name
///   one with @ref requireTeammate.
// ----------------------------------------------------------------------------
[[nodiscard]] Robot const& onlyRobot(CellContext const& p_context);

} // namespace robotik
