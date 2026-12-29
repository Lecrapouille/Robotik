// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ForwardKinematics.cpp
//! Predict the tool position at a new angle without commanding the motors.
// ****************************************************************************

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
        auto const before = robot.requireFramePose(tool);

        // Unspecified joints keep their measured angles. Both poses use the base frame.
        robotik::JointPosture proposed;
        proposed.angles["joint2"] = 0.3_rad;
        auto const predicted = robot.requireFramePose(tool, proposed);
        auto const& point = predicted.position;
        std::cout << "Predicted tool position in metres: " << point.x << ' '
                  << point.y << ' ' << point.z << '\n';

        // A kinematics query must leave the measured pose unchanged.
        auto const after = robot.requireFramePose(tool);
        bool const moved = robotik::distance(before, predicted).value() > 0.001;
        bool const unchanged = robotik::distance(before, after).value() < 1e-9;
        return moved && unchanged ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
