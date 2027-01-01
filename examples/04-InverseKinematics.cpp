// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 04-InverseKinematics.cpp
//! Find joint angles for a reachable point, then verify the solution by FK.
//!
//! Inverse kinematics is the opposite of lesson 3: the tool must be at this
//! point, which angles put it there? The solver searches from a first guess
//! (the seed). There can be several solutions, or none.
// ****************************************************************************

#include "robots/Arm6.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    // Load the arm with its physics (see lesson 1).
    std::unique_ptr<robotik::RobotScene> scene =
        robotik::require(robotik::RobotScene::open(robots::arm6::MODEL));
    robots::arm6::View const arm =
        robotik::require(robots::arm6::view(scene->robot()));

    robotik::Robot const& robot = arm.robot();
    std::string const& tool = robot.tool();

    // Step 1: choose a target. Forward kinematics gives the tool pose of a
    // known posture, so we are sure that the arm can reach this point.
    robots::arm6::Posture reference;
    reference.joint2 = 0.3_rad;
    robotik::Pose const target =
        robot.requireFramePose(tool, reference.named());

    // Step 2: choose the seed, near the solution. The solver goes from it to
    // a solution that is close, so the arm keeps a similar shape.
    robots::arm6::Posture seed;
    seed.joint2 = 0.25_rad;

    // Step 3: solve. IkGoal::Position asks for the point only: the tool can
    // have any orientation. IkGoal::Whole asks for both. The answer is empty
    // when no solution is found: always test it.
    std::optional<std::vector<double>> const solution = robot.inverseKinematics(
        tool, target, seed.named(), robotik::IkGoal::Position);
    if (!solution)
    {
        std::cerr << "No joint solution for the target\n";
        return EXIT_FAILURE;
    }

    // Step 4: check. The solution has one value for each joint, in the order
    // of the JointId. `postureOf` gives the names back. Different postures
    // can reach the same point, so compare positions, not angles.
    // To move the arm there, use way 4 of lesson 2: joints.moveTo(*solution).
    robotik::JointPosture const posture =
        robotik::postureOf(robot.joints(), *solution);
    robotik::Pose const reached = robot.requireFramePose(tool, posture);
    double const error = robotik::distance(target, reached).value();
    std::cout << "Position error: " << error << " m\n";
    return error < 0.001 ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
