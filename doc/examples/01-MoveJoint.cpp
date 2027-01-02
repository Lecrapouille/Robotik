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
//! This program starts a simulation on the computer. For physical motors,
//! use a driver and a RoboticCell as in lesson 24. The axis commands carry
//! over. The scene and its simulated clock stay on the computer.
//!
//! The program calls the joints by what they do: arm.shoulder(). The build writes
//! these names in generated/Arm6.hpp, from the file
//! doc/examples/robots/worlds/arm6.world.yaml. Lesson 2 shows how to command a joint
//! without this file, for a robot that you know only when the program runs.
// ****************************************************************************

#include "generated/Arm6.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>

// Gives the suffixes of the units: 0.3_rad, 4.0_s.
using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    // View is a generated set of accessors, not a 3D viewer. Lesson 00 shows
    // how arm.shoulder() and arm.joint2() select the same joint.
    // Step 1: open the arm with its physics. `simulate` answers a Result: the
    // robot, or the reason of the failure. `require` takes the robot or throws.
    // `scene` is a std::unique_ptr<robotik::RobotScene>: it owns the robot and
    // makes the time pass. `arm` is a robots::arm6::View: the robot by the names
    // of its joints, all found now. Later, no name is searched.
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());

    // Step 2: give the target. This joint turns, so its unit is the radian:
    // 0.3_m does not compile here, nor a wrong name. Nothing moves yet, the
    // command is only stored.
    robotik::Radians const target = 0.3_rad;
    arm.shoulder().moveTo(target);

    // Step 3: let 4 s of simulated time pass. The motor goes to the target
    // at a limited speed.
    if (scene->run(4.0_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        std::cerr << "The robot stopped before the end\n";
        return EXIT_FAILURE;
    }

    // Step 4: read the encoder. A command is a wish: only the measure says
    // where the joint is. Accept an error of 0.02 rad (about 1 degree). The
    // unit is printed with the number.
    robotik::Radians const angle = arm.shoulder().position();
    std::cout << "shoulder measured " << angle << ", target " << target << '\n';
    return robotik::isNear(angle, target, 0.02_rad) ? EXIT_SUCCESS
                                                    : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
