// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 05-ForwardKinematics.cpp
//! Predict where the tool goes, for an arm that turns and a robot that slides.
//!
//! Forward kinematics answers this question: if the joints have these values,
//! where is the tool? It is a calculation on the geometry of the robot. Use it
//! to test a posture before you send it to the motors.
//!
//! The same question is asked to two robots. The joints of the arm turn: their
//! values are angles. The joints of a Cartesian robot (a gantry, as in a 3D
//! printer) slide: their values are lengths.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"
#include "generated/robots/Gantry.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Prints how far a link would go.
//! @param p_now Where it is. A Pose is a position in metres and a rotation,
//!   relative to the base of the robot.
//! @param p_then Where it would be.
//! @return The displacement, in metres.
static robotik::Vector3 compare(char const* p_link,
                                robotik::Pose const& p_now,
                                robotik::Pose const& p_then)
{
    robotik::Vector3 const move = p_then.position - p_now.position;
    std::cout << p_link << " would move by " << move.x << ", " << move.y << ", "
              << move.z << " m\n";
    return move;
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the arm. The build wrote a structure with one field per joint,
    // `Posture`, from the model of the robot. Start from where the arm is, then
    // change the joint to test.
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());
    robots::arm6::Posture turned = arm.posture();
    turned.joint2 = 0.3_rad;
    // `tool` is the link at the end of the arm. `pose` comes from the measured
    // joints, `poseAt` from a posture: it calculates, and nothing moves.
    robotik::Vector3 const curve =
        compare("The tool", arm.tool().pose(), arm.poseAt(arm.tool(), turned));

    // Step 2: the Cartesian robot. Its joints slide, so the fields of its posture
    // are lengths: 0.2_rad for joint_x does not compile, a slide has no angle.
    // This robot needs no physics here: we only calculate.
    std::unique_ptr<robotik::RobotScene> gantry =
        robotik::require(robotik::RobotScene::open(
            robots::gantry::MODEL, { .physics = std::nullopt }));
    robots::gantry::View const slides =
        robotik::require(robots::gantry::view(gantry->robot()));
    robots::gantry::Posture moved;
    moved.joint_x = 0.2_m;
    moved.joint_y = 0.1_m;
    moved.joint_z = -0.05_m;
    robotik::Vector3 const line =
        compare("link_z",
                slides.link_z().pose(),
                slides.poseAt(slides.link_z(), moved));

    // Step 3: compare. For the Cartesian robot, the movement of the link is
    // the movement of the joints: one joint for each axis. For the arm, one
    // joint moves the tool on a circle: X and Z change together.
    bool const same = std::abs(line.x - 0.2) < 1e-9 &&
                      std::abs(line.y - 0.1) < 1e-9 &&
                      std::abs(line.z + 0.05) < 1e-9;
    bool const circle = std::abs(curve.x) > 0.01 && std::abs(curve.z) > 0.01;

    // Step 4: the real joint did not move, because we only calculated.
    robotik::Radians const angle = arm.shoulder().position();
    bool const still = std::abs(angle.value()) < 1e-9;
    return same && circle && still ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
