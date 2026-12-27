// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Observers.hpp
//! Observers ready to use: what most robots that move objects must see. Give
//! them to @ref robotik::PlanningDomain::observe under the name your domain
//! uses.
//!
//! @code
//! robotik::PlanningDomain& domain = mission.planning();
//! domain.observe("holding", robotik::observers::isHolding);
//! domain.observe("hand_empty", robotik::observers::isHandEmpty);
//! domain.observe("inside", robotik::observers::isInside);
//! @endcode
//!
//! @par Contract
//! - Promises: they read what the robots measure and the beliefs, never the
//!   truth. Unknown is not false: a cube that nobody saw is not outside the
//!   box.
//! - Expects: arguments as entity ids, in the order written below.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/Pddl.hpp"

namespace robotik::observers
{

// ----------------------------------------------------------------------------
//! @c (holding ?object): a robot of the team holds it. With two arguments,
//! @c (holding ?robot ?object): this robot does.
//! @return Unknown for a robot that is not in the team.
// ----------------------------------------------------------------------------
[[nodiscard]] Truth isHolding(CellContext const& p_context, Args p_args);

// ----------------------------------------------------------------------------
//! @c (hand_empty): no robot of the team holds something. With one argument,
//! @c (free ?robot): this robot holds nothing.
//! @return Unknown for a robot that is not in the team, or a team without
//!   gripper.
// ----------------------------------------------------------------------------
[[nodiscard]] Truth isHandEmpty(CellContext const& p_context, Args p_args);

// ----------------------------------------------------------------------------
//! @c (inside ?object ?place): the centre of the object is above the footprint
//! of the place, and nobody holds it. The place is a box, a pad, a zone.
//! @return Unknown when the robot has no belief about one of them.
// ----------------------------------------------------------------------------
[[nodiscard]] Truth isInside(CellContext const& p_context, Args p_args);

// ----------------------------------------------------------------------------
//! @c (seen ?object): a sensor saw it since the start of the run.
//! @return Never unknown.
// ----------------------------------------------------------------------------
[[nodiscard]] Truth isSeen(CellContext const& p_context, Args p_args);

} // namespace robotik::observers
