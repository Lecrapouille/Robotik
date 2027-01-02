// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LineModel.hpp
//! What the calculation of a straight line reads from a robot.
//!
//! The calculation reads the model of the robot, and uses the memory of its
//! kinematics. A robot that moves uses this memory at the same time. So the
//! calculation does not take a @c Robot: it takes these parts, which are those
//! of the robot (@ref robotik::planLinearMove) or a copy
//! (@ref robotik::LinePlanner).
//!
//! @par Contract
//! For the library only. The parts must live as long as the call.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"

#include <optional>
#include <string>
#include <vector>

namespace robotik::detail
{

// ****************************************************************************
//! The parts of a robot that a line needs (see the file comment).
// ****************************************************************************
struct LineModel
{
    Kinematics const& kinematics;    //!< Its memory is used by the call.
    JointSet const& joints;          //!< Names and limits; not the measures.
    std::vector<int> const& indices; //!< Place of each joint in the model.
    std::string const& robot;        //!< Its name, for a message.
};

// ----------------------------------------------------------------------------
//! @ref planLinearMove on the parts of a robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Motion>
planLine(LineModel const& p_model,
         MotionState const& p_from,
         std::string const& p_frame,
         Pose const& p_goal,
         MotionLimits const& p_limits,
         std::optional<Seconds> p_duration = std::nullopt);

// -----------------------------------------------------------------------------
//! The code of a planning error: its first word when it is a code
//! (@c singular: ...), else @c no_plan.
[[nodiscard]] inline std::string codeOf(std::string const& p_error)
{
    std::size_t const colon = p_error.find(':');
    if (colon == std::string::npos || p_error.find(' ') < colon)
    {
        return "no_plan";
    }
    return p_error.substr(0, colon);
}

} // namespace robotik::detail
