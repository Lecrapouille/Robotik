// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 03-ForwardKinematics.cpp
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

#include "robots/Arm6.hpp"
#include "robots/Gantry.hpp"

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
//! Predicts the movement of a link when the joints take a posture.
//! @return The displacement of the link, in metres. Nothing moves.
static robotik::Vector3 predict(robotik::Robot const& p_robot,
                                std::string const& p_link,
                                robotik::JointPosture const& p_posture)
{
    // A Pose is a position in metres and a rotation, relative to the base of
    // the robot. The first one comes from the measured joints, the second one
    // from the posture. A joint that the posture does not name keeps its value.
    robotik::Pose const now = p_robot.requireFramePose(p_link);
    robotik::Pose const then = p_robot.requireFramePose(p_link, p_posture);
    robotik::Vector3 const move = then.position - now.position;
    std::cout << p_robot.id() << ": " << p_link << " would move by " << move.x
              << ", " << move.y << ", " << move.z << " m\n";
    return move;
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the arm. The build wrote a structure with one field per joint,
    // `Posture`, from the model of the robot. Start from where the arm is, then
    // change the joint to test. `named` gives the names of the joints to the
    // functions that take any robot.
    std::unique_ptr<robotik::RobotScene> scene =
        robotik::require(robotik::RobotScene::open(robots::arm6::MODEL));
    robots::arm6::View const arm =
        robotik::require(robots::arm6::view(scene->robot()));
    robots::arm6::Posture turned = arm.posture();
    turned.joint2 = 0.3_rad;
    // The tool is the link at the end of the arm.
    robotik::Vector3 const curve =
        predict(arm.robot(), arm.robot().tool(), turned.named());

    // Step 2: the Cartesian robot. Its joints slide, so the fields of its posture
    // are lengths: 0.2_rad for joint_x does not compile, a slide has no angle.
    // This robot needs no physics here: we only calculate.
    std::unique_ptr<robotik::RobotScene> gantry =
        robotik::require(robotik::RobotScene::open(
            robots::gantry::MODEL, { .physics = std::nullopt }));
    robots::gantry::Posture moved;
    moved.joint_x = 0.2_m;
    moved.joint_y = 0.1_m;
    moved.joint_z = -0.05_m;
    robotik::Vector3 const line =
        predict(gantry->robot(), "link_z", moved.named());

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
