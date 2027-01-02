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
#include <optional>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Prints how a link would move: how far, and how much it would turn.
//! @param p_now Where it is. A Pose is a position in metres and an orientation (a
//!   quaternion), relative to the base of the robot.
//! @param p_then Where it would be.
static void printMove(char const* p_link,
                      robotik::Pose const& p_now,
                      robotik::Pose const& p_then)
{
    robotik::Vector3 const move = p_then.position - p_now.position;
    std::cout << p_link << " would move by " << move.x << ", " << move.y << ", "
              << move.z << " m and turn by "
              << robotik::angleBetween(p_now.rotation, p_then.rotation) << '\n';
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: open the two robots. We only calculate, so they need no physics: the
    // option is the same for both.
    robotik::RobotScene::Setup const still{ .physics = std::nullopt };
    auto const [arm_scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>(still));
    auto const [gantry_scene, gantry] =
        robotik::require(robotik::simulate<robots::gantry::View>(still));

    // Step 2: the arm. The build wrote a structure with one field per joint,
    // `Posture`, from the model of the robot. Start from where the arm is, then
    // change the joint to test.
    robots::arm6::Posture turned = arm.posture();
    turned.joint2 = 0.3_rad;
    // `tool` is the link at the end of the arm. `pose` comes from the measured
    // joints, `poseAt` from a posture: it calculates, and nothing moves.
    robotik::Pose const tool_now = arm.tool().pose();
    robotik::Pose const tool_then = arm.poseAt(arm.tool(), turned);
    printMove("The tool of the arm", tool_now, tool_then);

    // Step 3: the Cartesian robot. Its joints slide, so the fields of its posture
    // are lengths: 0.2_rad for joint_x does not compile, a slide has no angle.
    robots::gantry::Posture moved;
    moved.joint_x = 0.2_m;
    moved.joint_y = 0.1_m;
    moved.joint_z = -0.05_m;
    robotik::Pose const slide_now = gantry.link_z().pose();
    robotik::Pose const slide_then = gantry.poseAt(gantry.link_z(), moved);
    printMove("The last link of the gantry", slide_now, slide_then);

    // Step 4: compare. For the Cartesian robot, the movement of the link is the
    // movement of the joints, one joint for each axis, and the link does not
    // turn. For the arm, one joint moves the tool on a circle: X and Z change
    // together, and the tool turns by the angle of the joint.
    // Never compare two calculated numbers with ==: `isNear` accepts an error.
    robotik::Vector3 const slide = slide_then.position - slide_now.position;
    robotik::Vector3 const curve = tool_then.position - tool_now.position;
    bool const same = robotik::isNear(
        slide, robotik::Vector3(0.2, 0.1, -0.05), robotik::Length(1e-9));
    bool const straight = robotik::isNear(
        robotik::angleBetween(slide_now.rotation, slide_then.rotation),
        0.0_rad,
        1e-9_rad);
    bool const circle = std::abs(curve.x) > 0.01 && std::abs(curve.z) > 0.01;
    bool const turns = robotik::isNear(
        robotik::angleBetween(tool_now.rotation, tool_then.rotation),
        0.3_rad,
        1e-9_rad);
    return same && straight && circle && turns ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
