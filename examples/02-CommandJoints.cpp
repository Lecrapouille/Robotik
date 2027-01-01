// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 02-CommandJoints.cpp
//! The seven ways to command the joints, from the most common to the most
//! direct.
//!
//! | Way | Call | You give |
//! |-----|------|----------|
//! | 1 | @c runtime().hold(posture) | the posture at the start, by name |
//! | 2 | @c moveTo(handle, angle) | a target with its unit |
//! | 3 | @c moveTo(id, value) | a target without unit, for a loop |
//! | 4 | @c moveTo(values) | one target for each joint |
//! | 5 | @c follow(handle, angle, speed) | a reference at each step |
//! | 6 | @c spin(handle, speed) | a speed |
//! | 7 | @c push(handle, torque) | a torque |
//!
//! Use way 2 when you hesitate. Later lessons give the joints to a trajectory
//! (lesson 5) or to a skill (lesson 11).
// ****************************************************************************

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Lets the simulated time pass, in steps of 10 ms.
static void wait(robotik::RobotScene& p_arm, robotik::Seconds p_duration)
{
    if (p_arm.run(p_duration) != robotik::RobotRuntime::StepStatus::OK)
    {
        throw std::runtime_error("The robot stopped before the end");
    }
}

// -----------------------------------------------------------------------------
//! Compares the measured angle with the target. A wrong angle ends the program.
static void check(robotik::JointSet const& p_joints,
                  robotik::Revolute p_joint,
                  robotik::Radians p_target)
{
    robotik::Radians const angle = p_joints.position(p_joint);
    std::cout << "  " << p_joints.name(p_joint) << " measured " << angle.value()
              << " rad, target " << p_target.value() << " rad\n";
    if (std::abs((angle - p_target).value()) > 0.02)
    {
        throw std::runtime_error("The joint is not at its target");
    }
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));
        robotik::JointSet& joints = arm->robot().joints();

        // Find several joints at once. `bindJoints` checks all the names, then
        // says all that is wrong: better than to stop at the first error.
        robotik::Revolute base;
        robotik::Revolute shoulder;
        robotik::Revolute elbow;
        robotik::require(robotik::bindJoints(joints,
                                             { { "joint1", base },
                                               { "joint2", shoulder },
                                               { "joint3", elbow } }));

        std::cout << "Way 1: put the robot in a posture at the start\n";
        // The simulated arm is there at once, without a movement. The posture
        // is also the home of the robot. A joint without a name in the posture
        // keeps its angle. Do not use this to move the arm.
        robotik::JointPosture start;
        start.set("joint2", 0.1_rad);
        start.set("joint3", 0.2_rad);
        arm->runtime().hold(start);
        check(joints, shoulder, 0.1_rad);
        check(joints, elbow, 0.2_rad);

        std::cout << "Way 2: one joint, with its handle\n";
        // The compiler checks the unit. This is the way of lesson 1.
        joints.moveTo(shoulder, 0.3_rad);
        joints.moveTo(elbow, 0.5_rad);
        wait(*arm, 4.0_s);
        check(joints, shoulder, 0.3_rad);
        check(joints, elbow, 0.5_rad);

        std::cout << "Way 3: a loop over the numbers of the joints\n";
        // A JointId is an index, from 0 to countJoints() - 1. It is useful when
        // the program does not know the robot. The value is a plain number, in
        // the unit of the joint: nobody checks it. Here, all the joints go home.
        for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
        {
            joints.moveTo(id, joints.home(id));
        }
        wait(*arm, 4.0_s);
        check(joints, shoulder, 0.1_rad);
        check(joints, elbow, 0.2_rad);

        std::cout << "Way 4: all the joints at once\n";
        // One value for each joint, in the order of the JointId. Start from
        // the measured positions, then change the joints that must move. The
        // inverse kinematics (lesson 4) gives its solution in this form.
        std::vector<double> targets(joints.positions().begin(),
                                    joints.positions().end());
        targets[base.id()] = 0.2;
        targets[shoulder.id()] = 0.3;
        joints.moveTo(targets);
        wait(*arm, 4.0_s);
        check(joints, base, 0.2_rad);
        check(joints, shoulder, 0.3_rad);

        std::cout << "Way 5: a new reference at each step\n";
        // Here your program computes the path. At each step it gives the
        // position and the speed for the end of the step: 0.2 rad/s for 1 s.
        // The motor adds no speed limit, so the path must be smooth. If you
        // stop giving references, the joint brakes.
        robotik::AngularVelocity const speed = 0.2_rad_per_s;
        robotik::Seconds const period = 0.01_s;
        robotik::Radians const from = joints.position(shoulder);
        for (int tick = 1; tick <= 100; ++tick)
        {
            robotik::Radians const reference = from + speed * period * tick;
            joints.follow(shoulder, reference, speed);
            wait(*arm, period);
        }
        // End with a fixed target: the joint arrives there and stays.
        robotik::Radians const end = from + 0.2_rad;
        joints.moveTo(shoulder, end);
        wait(*arm, 2.0_s);
        check(joints, shoulder, end);

        std::cout << "Way 6: a speed\n";
        // For a wheel or a conveyor. The joint turns until the next command.
        // Friction slows it: the real speed is lower than the request.
        robotik::Radians const before_spin = joints.position(base);
        joints.spin(base, 0.5_rad_per_s);
        wait(*arm, 1.0_s);
        std::cout << "  joint1 speed " << joints.velocity(base).value()
                  << " rad/s, request 0.5 rad/s\n";
        // `hold` keeps the joint where it is now: use it as a brake.
        joints.hold(base);
        wait(*arm, 1.0_s);
        robotik::Radians const after_spin = joints.position(base);

        std::cout << "Way 7: a torque\n";
        // No loop corrects the position or the speed. Keep this way for a
        // controller that computes the torques itself. The compensation of
        // gravity stays active. `joints.release(base)` removes it too: the
        // joint is then free, and an arm falls.
        joints.push(base, robotik::Torque(3.0));
        wait(*arm, 0.5_s);
        joints.hold(base);
        wait(*arm, 1.0_s);
        robotik::Radians const after_push = joints.position(base);
        std::cout << "  joint1 went from " << before_spin.value() << " to "
                  << after_spin.value() << " rad with a speed, then to "
                  << after_push.value() << " rad with a torque\n";

        // These two ways have no target angle. Check only that the joint moved.
        bool const spun = after_spin > before_spin + 0.05_rad;
        bool const pushed = after_push > after_spin + 0.05_rad;
        return spun && pushed ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
