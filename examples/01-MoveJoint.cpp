// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 01-MoveJoint.cpp
//! The ways to command a joint, from the most common to the most direct.
//!
//! A robot arm is a chain of rigid parts (links) connected by joints. Each
//! joint of this arm turns, so its position is an angle in radians. You give a
//! command, the simulated motor follows it, and the encoder measures the result.
//!
//! | Way | Call | You give |
//! |-----|------|----------|
//! | 1 | @c runtime().hold(posture) | the posture at the start, by name |
//! | 2 | @c moveTo(handle, angle) | a target with its unit |
//! | 3 | @c moveTo(id, value) | a target without unit, for a loop |
//! | 4 | @c moveTo(values) | one target for each joint |
//! | 5 | @c follow(id, position, speed) | a reference at each step |
//! | 6 | @c spin(handle, speed) | a speed |
//! | 7 | @c push(handle, torque) | a torque |
//!
//! Use way 2 when you hesitate. Later lessons give the joints to a trajectory
//! (lesson 4) or to a skill (lesson 10).
// ****************************************************************************

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

// Gives the suffixes of the units: 0.3_rad, 4.0_s.
using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Lets the simulated time pass. A command only stores what you ask: nothing
//! moves until the robot steps. This call makes steps of 10 ms.
//! @param p_arm The robot and its physics.
//! @param p_duration Simulated time, not the time of your clock.
static void wait(robotik::RobotScene& p_arm, robotik::Seconds p_duration)
{
    if (p_arm.run(p_duration) != robotik::RobotRuntime::StepStatus::OK)
    {
        throw std::runtime_error("The robot stopped before the end");
    }
}

// -----------------------------------------------------------------------------
//! Compares the measured angle with the target. A command is a wish: only the
//! measure says where the joint is.
//! @return True when the error is at most 0.02 rad (about 1 degree).
static bool isAt(robotik::JointSet const& p_joints,
                 robotik::Revolute p_joint,
                 robotik::Radians p_target)
{
    robotik::Radians const angle = p_joints.position(p_joint);
    std::cout << p_joints.name(p_joint.id) << " measured " << angle.value()
              << " rad, target " << p_target.value() << " rad\n";
    return std::abs((angle - p_target).value()) <= 0.02;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Load the arm with its physics. `open` answers a Result: the robot, or
        // the reason of the failure. `require` takes the robot or throws.
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));

        // All the joints of the robot: their measures and their commands.
        robotik::JointSet& joints = arm->robot().joints();

        // Find each joint once by its name in the URDF file, then keep the
        // handle. Revolute means that the joint turns: its unit is the radian.
        // A joint that slides has a Prismatic handle and uses metres.
        robotik::Revolute const base = joints.requireRevolute("joint1");
        robotik::Revolute const shoulder = joints.requireRevolute("joint2");
        robotik::Revolute const elbow = joints.requireRevolute("joint3");

        std::cout << "Way 1: put the robot in a posture at the start\n";
        // The simulated arm is there at once, without a movement. The posture
        // is also the home of the robot. A joint without a name in the posture
        // keeps its angle. Do not use this to move the arm.
        robotik::JointPosture start;
        start.angles["joint2"] = 0.1_rad;
        start.angles["joint3"] = 0.2_rad;
        arm->runtime().hold(start);
        if (!isAt(joints, shoulder, 0.1_rad) || !isAt(joints, elbow, 0.2_rad))
        {
            return 2;
        }

        std::cout << "Way 2: one joint, with a typed handle\n";
        // The compiler checks the unit: 0.3_m does not compile here. The motor
        // does not jump to the target. It goes there at a limited speed.
        joints.moveTo(shoulder, 0.3_rad);
        wait(*arm, 4.0_s);
        if (!isAt(joints, shoulder, 0.3_rad))
        {
            return 2;
        }

        std::cout << "Way 3: one joint, with its number\n";
        // A JointId is an index. It is useful in a loop over all the joints.
        // The value is a plain number, in rad here: nobody checks the unit.
        robotik::JointId const elbow_id = joints.require("joint3");
        joints.moveTo(elbow_id, 0.5);
        wait(*arm, 4.0_s);
        if (!isAt(joints, elbow, 0.5_rad))
        {
            return 2;
        }

        std::cout << "Way 4: all the joints at once\n";
        // One value for each joint, in the order of the JointId. Start from
        // the measured positions, then change the joints that must move. The
        // inverse kinematics (lesson 3) gives its solution in this form.
        std::vector<double> targets(joints.positions().begin(),
                                    joints.positions().end());
        targets[base.id] = 0.2;
        targets[shoulder.id] = 0.1;
        joints.moveTo(targets);
        wait(*arm, 4.0_s);
        if (!isAt(joints, base, 0.2_rad) || !isAt(joints, shoulder, 0.1_rad))
        {
            return 2;
        }

        std::cout << "Way 5: a new reference at each step\n";
        // Here your program computes the path. At each step it gives the
        // position and the speed for the end of the step: 0.2 rad/s for 1 s.
        // The motor adds no speed limit, so the path must be smooth. If you
        // stop giving references, the joint brakes.
        constexpr double SPEED = 0.2;
        constexpr double PERIOD = 0.01;
        double const from = joints.position(shoulder).value();
        for (int tick = 1; tick <= 100; ++tick)
        {
            joints.follow(shoulder.id, from + SPEED * PERIOD * tick, SPEED);
            wait(*arm, robotik::Seconds(PERIOD));
        }
        // End with a fixed target: the joint arrives there and stays.
        robotik::Radians const end(from + SPEED);
        joints.moveTo(shoulder, end);
        wait(*arm, 2.0_s);
        if (!isAt(joints, shoulder, end))
        {
            return 2;
        }

        std::cout << "Way 6: a speed\n";
        // For a wheel or a conveyor. The joint turns until the next command.
        // Friction slows it: the real speed is lower than the request.
        robotik::Radians const before_spin = joints.position(base);
        joints.spin(base, robotik::AngularVelocity(0.5));
        wait(*arm, 1.0_s);
        std::cout << "joint1 speed " << joints.velocity(base).value()
                  << " rad/s, request 0.5 rad/s\n";
        // `hold` keeps the joint where it is now: use it as a brake.
        joints.hold(base.id);
        wait(*arm, 1.0_s);
        robotik::Radians const after_spin = joints.position(base);

        std::cout << "Way 7: a torque\n";
        // No loop corrects the position or the speed. Keep this way for a
        // controller that computes the torques itself. The compensation of
        // gravity stays active. `joints.release(id)` removes it too: the
        // joint is then free, and the arm falls.
        joints.push(base, robotik::Torque(3.0));
        wait(*arm, 0.5_s);
        joints.hold(base.id);
        wait(*arm, 1.0_s);
        robotik::Radians const after_push = joints.position(base);
        std::cout << "joint1 went from " << before_spin.value() << " to "
                  << after_spin.value() << " rad with a speed, then to "
                  << after_push.value() << " rad with a torque\n";

        // These two ways have no target angle. Check only that the joint moved.
        // The exit code is 0 for a success and 2 for a wrong result.
        bool const spun = after_spin > before_spin + 0.05_rad;
        bool const pushed = after_push > after_spin + 0.05_rad;
        return spun && pushed ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
