// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file JointCommands.hpp
//! Shared numerical boundary for manual and trajectory joint commands.
//! @par Contract
//! Targets are indexed by JointId in rad or m. Extra entries are ignored;
//! bounded joints are clamped before the typed command is sent.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <span>

namespace robotik::detail
{
//! Keeps a joint target inside its physical limits.
template <class Position>
inline Position clampJoint(JointSet const& p_joints,
                           JointHandle<Position> p_joint,
                           Position p_value)
{
    JointLimits<Position> const limits = p_joints.limits(p_joint);
    return isBounded(limits) ? std::clamp(p_value, limits.lower, limits.upper)
                             : p_value;
}

//! Applies an IK or trajectory result through the typed joint API.
inline void applyJointPositions(Robot& p_robot,
                                std::span<double const> p_positions)
{
    JointSet& joints = p_robot.joints();
    std::size_t const count =
        std::min(joints.countJoints(), p_positions.size());
    for (JointId id = 0; id < count; ++id)
    {
        if (joints.isPrismatic(id))
        {
            Prismatic const joint = joints.requirePrismatic(id);
            Axis(joints, joint)
                .moveTo(clampJoint(joints, joint, Length(p_positions[id])));
        }
        else
        {
            Revolute const joint = joints.requireRevolute(id);
            Axis(joints, joint)
                .moveTo(clampJoint(joints, joint, Radians(p_positions[id])));
        }
    }
}

} // namespace robotik::detail
