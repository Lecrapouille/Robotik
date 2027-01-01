// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 01-MoveJoint.cpp
//! Command one joint of a simulated arm, then read where it is.
//!
//! A robot arm is a chain of rigid parts (links) connected by joints. Each
//! joint of this arm turns, so its position is an angle in radians. You give a
//! target, the simulated motor goes there, and the encoder measures the result.
// ****************************************************************************

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>

// Gives the suffixes of the units: 0.3_rad, 4.0_s.
using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: load the arm with its physics. `open` answers a Result: the
        // robot, or the reason of the failure. `require` takes the robot or
        // throws.
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));
        robotik::JointSet& joints = arm->robot().joints();

        // Step 2: find the joint by its name, once, before the movement. The
        // handle replaces the name: it is a small number, without a search.
        // Revolute means that the joint turns, so its unit is the radian.
        robotik::Revolute const shoulder = joints.requireRevolute("joint2");

        // Step 3: give the target. The compiler checks the unit: 0.3_m does not
        // compile here. Nothing moves yet, the command is only stored.
        robotik::Radians const target = 0.3_rad;
        joints.moveTo(shoulder, target);

        // Step 4: let 4 s of simulated time pass. The motor goes to the target
        // at a limited speed.
        if (arm->run(4.0_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            std::cerr << "The robot stopped before the end\n";
            return EXIT_FAILURE;
        }

        // Step 5: read the encoder. A command is a wish: only the measure says
        // where the joint is. Accept an error of 0.02 rad (about 1 degree).
        robotik::Radians const angle = joints.position(shoulder);
        std::cout << "joint2 measured " << angle.value() << " rad, target "
                  << target.value() << " rad\n";
        return std::abs((angle - target).value()) <= 0.02 ? EXIT_SUCCESS
                                                         : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
