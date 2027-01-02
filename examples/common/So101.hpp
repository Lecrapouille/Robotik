// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file So101.hpp
//! The joints of the two SO-101 arms, for the loops of lessons 22 and 26.
//!
//! robotik-gen wrote a class for each arm, with the same names of joints. A table
//! of axes is shorter than six lines for each thing to do with all the joints.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Axis.hpp"

#include <array>
#include <cstddef>

namespace so101
{

//! Number of joints of an arm, the gripper included.
inline constexpr std::size_t COUNT = 6U;
//! The joints of an arm, from the base to the gripper.
using Axes = std::array<robotik::Axis<robotik::Radians>, COUNT>;

// ----------------------------------------------------------------------------
//! @param p_arm The leader or the follower.
//! @return Its joints, from the base to the gripper.
// ----------------------------------------------------------------------------
template <class View>
[[nodiscard]] Axes axesOf(View const& p_arm)
{
    return { p_arm.shoulder_pan(), p_arm.shoulder_lift(), p_arm.elbow_flex(),
             p_arm.wrist_flex(),   p_arm.wrist_roll(),    p_arm.gripper() };
}

} // namespace so101
