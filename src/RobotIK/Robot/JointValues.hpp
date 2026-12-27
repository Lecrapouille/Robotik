// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file JointValues.hpp
//! From a posture written with names to the values of the joints of a robot.
//!
//! @par Contract
//! For the core only, and outside the control cycle: it searches the joints
//! by name and allocates. An error names the joint that the robot does not
//! have.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <utility>
#include <vector>

namespace robotik
{

//! Values of some joints, by id (rad for a turning joint, m for a sliding
//! one).
using JointValues = std::vector<std::pair<JointId, double>>;

// ----------------------------------------------------------------------------
//! @param p_robot Robot of the joints.
//! @param p_posture Joints by name; the others are left out.
//! @return Their values; an error for an unknown joint, or one of the other
//!   kind (a length for a turning joint).
// ----------------------------------------------------------------------------
[[nodiscard]] Result<JointValues> toValues(Robot const& p_robot,
                                           JointPosture const& p_posture);

} // namespace robotik
