// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file InverseKinematics.cpp
//! Find joint angles for a reachable point, then verify the solution by FK.
// ****************************************************************************

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        auto arm = robotik::require(robotik::StandaloneRobot::open(
            "robotik.robots.generic.arm6.robot_6axis"));

        auto const& robot = arm.robot();
        auto const& tool = robot.getTool();

        // Generate a reachable target independently of the solver's starting pose.
        robotik::JointPosture reference;
        reference.angles["joint2"] = 0.3_rad;
        auto const target = robot.requireFramePose(tool, reference);
        robotik::JointPosture seed;
        seed.angles["joint2"] = 0.25_rad;
        auto const solution =
            robot.inverseKinematics(tool, target, seed, robotik::IkGoal::Position);
        if (!solution)
        {
            std::cerr << "No joint solution for the target\n";
            return 2;
        }

        // Different postures can reach the same point. Compare positions, not angles.
        auto const posture = robotik::postureOf(robot.getJoints(), *solution);
        auto const reached = robot.requireFramePose(tool, posture);
        double const error = robotik::distance(target, reached).value();
        std::cout << "Position error: " << error << " m\n";
        return error < 0.001 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
