// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 03-CommandJoints.cpp
//! The four commands of a joint, for a robot that the program does not know when
//! it is compiled.
//!
//! In lesson 2, the build wrote the class of the arm, and `arm.shoulder()` gave
//! a joint. Here the program only has the name of a model and the name of a
//! joint, as two texts: a person could type them. It finds the joint once. It
//! then has the same object as in lesson 2, a `robotik::Axis`.
//!
//! | Command | You give | Unit: joint that turns, that slides | For |
//! |---------|----------|-------------------------------------|-----|
//! | @c moveTo(position) | a target | rad, m | most movements |
//! | @c moveTo(position, speed) | the same, slower | rad/s, m/s | a careful movement |
//! | @c follow(position, speed) | a reference at each step | rad and rad/s, m and m/s | a path that you compute |
//! | @c spin(speed) | a speed | rad/s, m/s | a wheel, a conveyor |
//! | @c push(effort) | a torque, a force | N.m, N | a controller that you write |
//!
//! All the units are those of the SI. The types say them: 0.3_rad is an angle, and
//! the compiler converts 17.0_deg, but refuses 0.3_m for a joint that turns.
//!
//! Use `moveTo` when you hesitate. To command all the joints with a table of
//! numbers, for a learned policy or a solver, read doc/reference/api/joints.md.
// ****************************************************************************

#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: open the model, then find the joint. `simulate<View>` of lesson 2
    // needs a class that the build wrote for one robot. Here the robot is a text,
    // known when the program runs, so there is no such class: `open` takes the
    // text. A wrong name, or a joint that slides, is refused here, before the
    // robot moves. For a joint that slides, write robotik::Length in place of
    // robotik::Radians.
    std::unique_ptr<robotik::RobotScene> const scene = robotik::require(
        robotik::RobotScene::open("robotik.robots.generic.arm6.robot_6axis"));
    robotik::Axis<robotik::Radians> const base = robotik::require(
        robotik::axis<robotik::Radians>(scene->robot().joints(), "joint1"));

    // Step 2: a target. Without a speed, the target of the motor moves at half of
    // the largest speed of the model: 1 rad/s for this joint. The second command
    // asks for 0.1 rad/s. Only time makes the robot move, and there are two ways
    // to make it pass:
    //  - `scene->run(4.0_s)` makes all the steps of 4 s, then returns;
    //  - `scene->step(0.01_s)` makes one step of 10 ms. Use it in a loop, when the
    //    program must read or command something between two steps.
    // `run` calls `step`. Neither waits for the clock of the computer.
    base.moveTo(0.3_rad);
    robotik::require(scene->run(4.0_s));
    bool right = base.hasReached(0.02_rad);
    std::cout << "moveTo: " << base.name() << " is at " << base.position()
              << '\n';
    base.moveTo(0.0_rad, 0.1_rad_per_s);
    robotik::require(scene->run(1.0_s));
    std::cout << "moveTo at 0.1 rad/s: after 1 s, " << base.position() << '\n';
    right = base.position() > 0.15_rad && base.position() < 0.28_rad && right;

    // Step 3: a new reference at each step: 0.2 rad/s for 1 s. The motor adds no
    // speed limit, so the path must be smooth. If you stop giving references,
    // the joint brakes. Lesson 7 computes better paths.
    // This loop commands at each step, so it calls `step`, which answers a status
    // in place of a text: a control loop must not build a message.
    robotik::AngularVelocity const speed = 0.2_rad_per_s;
    robotik::Seconds const period = 0.01_s;
    robotik::Radians const from = base.position();
    for (int tick = 1; tick <= 100; ++tick)
    {
        base.follow(from + speed * period * tick, speed);
        if (scene->step(period) != robotik::RobotRuntime::StepStatus::OK)
        {
            std::cerr << "The robot stopped before the end\n";
            return EXIT_FAILURE;
        }
    }
    // End with a fixed target: the joint arrives there and stays.
    base.moveTo(from + 0.2_rad);
    robotik::require(scene->run(2.0_s));
    right = base.hasReached(0.02_rad) && right;
    std::cout << "follow: " << base.position() << '\n';

    // Step 4: a speed. The joint turns until the next command. Friction slows it:
    // the real speed is lower than the request. `hold` keeps the joint where it is
    // now: use it as a brake.
    robotik::Radians const before_spin = base.position();
    base.spin(0.5_rad_per_s);
    robotik::require(scene->run(1.0_s));
    std::cout << "spin: " << base.velocity() << ", request 0.5 rad/s\n";
    base.hold();
    robotik::require(scene->run(1.0_s));
    robotik::Radians const before_push = base.position();
    right = before_push > before_spin + 0.05_rad && right;

    // Step 5: a torque. No loop corrects the position or the speed. The
    // compensation of gravity stays active. `release` removes it too: the joint
    // is then free, and an arm falls.
    base.push(robotik::Torque(3.0));
    robotik::require(scene->run(0.5_s));
    base.hold();
    robotik::require(scene->run(1.0_s));
    std::cout << "push: from " << before_push << " to " << base.position()
              << '\n';
    right = base.position() > before_push + 0.05_rad && right;
    return right ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
