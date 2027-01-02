// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 06-InverseKinematics.cpp
//! Find joint angles for a point, verify them by calculation, then go there.
//!
//! Inverse kinematics is the opposite of lesson 5: the tool must be at this
//! point, which angles put it there? The solver searches from a first guess
//! (the seed). There can be several solutions, or none.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <optional>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());

    // Step 1: choose a target. Forward kinematics gives the tool pose of a
    // known posture, so we are sure that the arm can reach this point.
    robots::arm6::Posture reference;
    reference.joint2 = 0.3_rad;
    robotik::Pose const target = arm.poseAt(arm.tool(), reference);

    // Step 2: choose the seed, near the solution. The solver goes from it to
    // a solution that is close, so the arm keeps a similar shape.
    robots::arm6::Posture seed;
    seed.joint2 = 0.25_rad;

    // Step 3: solve. `postureAt` is the opposite of `poseAt`. IkGoal::Position
    // asks for the point only: the tool can have any orientation. IkGoal::Whole
    // asks for both. The answer is empty when no solution is found: always test
    // it. Until here the arm did not move: these are calculations.
    std::optional<robots::arm6::Posture> const solution =
        arm.postureAt(arm.tool(), target, seed, robotik::IkGoal::Position);
    if (!solution)
    {
        std::cerr << "No joint solution for the target\n";
        return EXIT_FAILURE;
    }

    // Step 4: check by calculation, before the arm moves. Different postures
    // can reach the same point, so compare positions, not angles.
    robotik::Length const calculated =
        robotik::distance(target, arm.poseAt(arm.tool(), *solution));
    std::cout << "Error of the calculation: " << calculated << '\n';

    // Step 5: go there. Now the motors need time, as in lesson 2. The measured
    // error is larger: it contains the one of the motors.
    arm.moveTo(*solution);
    robotik::require(scene->run(4.0_s));
    robotik::Length const measured =
        robotik::distance(target, arm.tool().pose());
    std::cout << "Error of the arm: " << measured << '\n';
    return calculated < 0.001_m && measured < 0.02_m ? EXIT_SUCCESS
                                                     : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
