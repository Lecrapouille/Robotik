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
//!
//! The program calls the joints by what they do: arm.shoulder(). The build writes
//! these names in robots/Arm6.hpp, from the file
//! examples/robots/worlds/arm6.world.yaml. Lesson 2 shows how to command a joint
//! without this file, for a robot that you know only when the program runs.
// ****************************************************************************

#include "robots/Arm6.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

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
        std::unique_ptr<robotik::RobotScene> scene =
            robotik::require(robotik::RobotScene::open(robots::arm6::MODEL));

        // Step 2: get the arm by the names of its joints. `view` finds them once,
        // before the movement: later, no name is searched.
        robots::arm6::View const arm =
            robotik::require(robots::arm6::view(scene->robot()));

        // Step 3: give the target. This joint turns, so its unit is the radian:
        // 0.3_m does not compile here, nor a wrong name. Nothing moves yet, the
        // command is only stored.
        robotik::Radians const target = 0.3_rad;
        arm.shoulder().moveTo(target);

        // Step 4: let 4 s of simulated time pass. The motor goes to the target
        // at a limited speed.
        if (scene->run(4.0_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            std::cerr << "The robot stopped before the end\n";
            return EXIT_FAILURE;
        }

        // Step 5: read the encoder. A command is a wish: only the measure says
        // where the joint is. Accept an error of 0.02 rad (about 1 degree). The
        // unit is printed with the number.
        robotik::Radians const angle = arm.shoulder().position();
        std::cout << "shoulder measured " << angle << ", target " << target
                  << '\n';
        return robotik::isNear(angle, target, 0.02_rad) ? EXIT_SUCCESS
                                                        : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
