// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StandardSkills.hpp
//! The two skills every robot has: @c Home (back to its rest pose) and
//! @c Stop (everything stops, before any other skill). Private to the mission.
//!
//! @par Contract
//! - Promises: with several robots, the names start with the robot
//!   (@c left.Home). A robot without actuator gets none.
//! - Expects: the actuators are added.
//! - Errors: a skill of the same name is a @c std::logic_error.
// ****************************************************************************

#pragma once

namespace robotik
{

class RoboticCell;
class SkillScheduler;

//! Adds @c Home and @c Stop for each robot of the team.
void addStandardSkills(SkillScheduler& p_skills, RoboticCell& p_team);

} // namespace robotik
