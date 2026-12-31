// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 02-ForwardKinematics.cpp
//! Predict the tool position at a new angle without commanding the motors.
//!
//! Forward kinematics answers this question: if the joints have these angles,
//! where is the tool? It is a calculation on the geometry of the robot. Use it
//! to test a posture before you send it to the motors.
// ****************************************************************************

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <exception>
#include <iostream>
#include <memory>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Load the arm with its physics (see lesson 1).
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));

        // The robot is const here: this program can read it but not command it.
        robotik::Robot const& robot = arm->robot();

        // The tool is the link at the end of the arm. It is found by its name.
        std::string const& tool = robot.tool();

        // A Pose is a position in metres and a rotation. This one comes from the
        // measured angles. It is relative to the base of the robot.
        robotik::Pose const before = robot.requireFramePose(tool);

        // Describe a posture by the names of the joints. A joint that you do not
        // name keeps its measured angle. A posture is data: nothing moves.
        robotik::JointPosture proposed;
        proposed.angles["joint2"] = 0.3_rad;

        // Same question, for the proposed posture: this is the prediction.
        robotik::Pose const predicted = robot.requireFramePose(tool, proposed);
        robotik::Vector3 const& point = predicted.position;
        std::cout << "Predicted tool position in metres: " << point.x << ' '
                  << point.y << ' ' << point.z << '\n';

        // Check two things. The predicted point is different from the first one,
        // and the real tool did not move, because we only calculated.
        robotik::Pose const after = robot.requireFramePose(tool);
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
