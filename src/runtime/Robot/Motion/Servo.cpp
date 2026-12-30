// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Motion/Servo.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>

namespace robotik
{

// -----------------------------------------------------------------------------
double minimumJerk(double p_progress) noexcept
{
    double const s = std::clamp(p_progress, 0.0, 1.0);
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

// -----------------------------------------------------------------------------
bool servoTool(Robot& p_robot, Pose const& p_target, JointGroup const* p_arm)
{
    auto const solution = p_robot.inverseKinematics(p_robot.tool(), p_target);
    if (!solution)
    {
        return false;
    }
    // The solution is a full posture indexed by joint, even for a sparse group.
    JointSet& joints = p_robot.joints();
    if (p_arm != nullptr)
    {
        for (JointId const id : p_arm->joints())
        {
            joints.moveTo(id, (*solution)[id]);
        }
        return true;
    }
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        joints.moveTo(id, (*solution)[id]);
    }
    return true;
}

} // namespace robotik
