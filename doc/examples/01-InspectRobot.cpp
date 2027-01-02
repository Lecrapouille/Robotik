// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 01-InspectRobot.cpp
//! Ask a robot what it has: its joints, their limits and its links.
//!
//! A robot arm is a chain of rigid parts (links) connected by joints. A file, the
//! model of the robot (URDF), gives a name to each one. Before you command a robot
//! that you do not know, read these names.
//!
//! The maker of this arm called its joints joint1 to joint6. In the next lessons
//! the program writes arm.shoulder(). This program shows where that name comes
//! from:
//! @li doc/examples/robots/worlds/arm6.world.yaml says: aliases: { shoulder: joint2 };
//! @li during the build, the program robotik-gen reads this file and writes a C++
//!     class, robots::arm6::View, with one method per joint and per link;
//! @li the class is in the folder of the build:
//!     build/linux-gcc-debug/gen/generated/robots/Arm6.hpp. Open it to read every
//!     name, or let your editor propose them after "arm.".
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

// -----------------------------------------------------------------------------
//! Prints one joint: its name, its range and its largest speed. The unit is
//! printed with each value.
template <class Handle>
static void print(robotik::JointSet const& p_joints, Handle p_joint)
{
    auto const limits = p_joints.limits(p_joint);
    std::cout << "  " << p_joints.name(p_joint) << ": from " << limits.lower
              << " to " << limits.upper << ", " << limits.velocity
              << " at most\n";
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: open the model of the arm, by its name in data/packs. We only read,
    // so we ask for no physics: nothing can move.
    std::unique_ptr<robotik::RobotScene> const scene =
        robotik::require(robotik::RobotScene::open(
            robots::arm6::MODEL, { .physics = std::nullopt }));
    robotik::Robot& robot = scene->robot();

    // Step 2: the joints. Each one has a number, its JointId, from 0. A joint
    // that turns is `Revolute`: its values are angles, in radians. A joint that
    // slides is `Prismatic`: its values are lengths, in metres.
    robotik::JointSet const& joints = robot.joints();
    std::cout << joints.countJoints() << " joints:\n";
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        if (joints.isPrismatic(id))
        {
            print(joints, joints.requirePrismatic(id));
        }
        else
        {
            print(joints, joints.requireRevolute(id));
        }
    }

    // Step 3: the links. The tool is the link that works: a gripper, a pen.
    std::cout << "Links:";
    for (std::string const& link : robot.kinematics().linkFrames())
    {
        std::cout << ' ' << link;
    }
    std::cout << "\nTool: " << robot.tool() << '\n';

    // Step 4: the same robot through its generated class. `view` looks for each
    // name in the robot, once, and answers the class or what is missing. Then a
    // wrong name does not compile: arm.sholder() is an error of the compiler.
    robots::arm6::View const arm = robotik::require(robots::arm6::view(robot));
    std::cout << "arm.waist() is " << arm.waist().name()
              << ", arm.shoulder() is " << arm.shoulder().name()
              << ", arm.elbow() is " << arm.elbow().name() << '\n';

    bool const named = arm.waist().name() == "joint1" &&
                       arm.shoulder().name() == "joint2" &&
                       arm.elbow().name() == "joint3";
    return joints.countJoints() == 6U && named ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
