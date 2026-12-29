// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

//! @file ArmMotion.hpp
//! Shared position commands for the tray and machine tending demos.
//! @par Contract
//! The target is in the robot base frame. A failed IK leaves all joints alone.

#pragma once

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>

namespace demo_motion
{

// -----------------------------------------------------------------------------
//! Clamp progress to a smooth start and stop with zero endpoint acceleration.
inline double minimumJerk(double p_s)
{
    double const s = std::clamp(p_s, 0.0, 1.0);
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

// -----------------------------------------------------------------------------
//! Command all joints unless the caller reserves some for a separate tool.
inline bool servo(robotik::Robot& p_robot,
                  robotik::Pose const& p_target,
                  robotik::JointGroup const* p_arm = nullptr)
{
    auto const solution = p_robot.inverseKinematics(p_robot.getTool(), p_target);
    if (!solution)
    {
        return false;
    }
    robotik::JointSet& joints = p_robot.getJoints();
    // IK returns a full posture indexed by joint ID, even for a sparse group.
    if (p_arm != nullptr)
    {
        for (auto const id : p_arm->getJoints())
        {
            joints.moveTo(id, (*solution)[id]);
        }
        return true;
    }
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        joints.moveTo(id, (*solution)[id]);
    }
    return true;
}

} // namespace demo_motion
