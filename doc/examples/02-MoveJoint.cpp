// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 02-MoveJoint.cpp
//! Command one joint of a simulated arm, then read where it is.
//!
//! You give a target, the motor goes there, and the encoder measures the result.
//!
//! This program is a simulation: there is no real arm, and the time is calculated.
//! The commands of the joints are the same on a real robot, but the opening is
//! not: lesson 4 shows the ways to open a robot, and lesson 24 uses a driver.
//!
//! The names come from a class that the build wrote, as lesson 1 shows. Lesson 3
//! commands a joint without this class, for a robot that you know only when the
//! program runs.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>

// Gives the suffixes of the units: 0.3_rad, 4.0_s.
using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: open a simulated arm. The function gives two things:
    //  - `scene`, a std::unique_ptr<robotik::RobotScene>: the simulated world. It
    //    owns the robot, calculates its physics and makes the time pass. A real
    //    robot has no scene;
    //  - `arm`, a robots::arm6::View: the robot by the names of its parts. It is
    //    a view because it owns nothing: it looks at the robot of the scene. Keep
    //    the scene as long as you use the arm.
    // The answer is a Result: the two things, or the reason of the failure.
    // `require` takes them, or throws an exception with the reason.
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());

    // Step 2: give the target. This joint turns, so its unit is the radian:
    // 0.3_m does not compile here, nor a wrong name. Nothing moves yet, the
    // command is only stored.
    robotik::Radians const target = 0.3_rad;
    arm.shoulder().moveTo(target);

    // Step 3: let 4 s of simulated time pass. The computer calculates them in
    // some milliseconds. The target of the motor moves at half of the largest
    // speed of this joint in the model (1.8 rad/s), so 0.3 rad take about 0.33 s.
    // The rest of the time lets the arm settle.
    robotik::require(scene->run(4.0_s));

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
