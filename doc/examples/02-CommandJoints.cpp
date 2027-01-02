// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 02-CommandJoints.cpp
//! The four commands of a joint, for a robot that the program does not know when
//! it is compiled.
//!
//! In lesson 1, the build wrote the class of the arm, and `arm.shoulder()` gave
//! a joint. Here the program only has the name of a model and the name of a
//! joint, as two texts: a person could type them. It finds the joint once. It
//! then has the same object as in lesson 1, a `robotik::Axis`.
//!
//! | Command | You give | For |
//! |---------|----------|-----|
//! | @c moveTo(angle) | a position (rad or m) | most movements |
//! | @c follow(angle, speed) | position and speed (rad, rad/s or m, m/s) | a path that you compute |
//! | @c spin(speed) | a speed (rad/s or m/s) | a wheel, a conveyor |
//! | @c push(torque) | a torque (N m) or force (N) | a controller that you write |
//!
//! Use `moveTo` when you hesitate. To command all the joints with a table of
//! numbers, for a learned policy or a solver, read doc/reference/api/joints.md.
// ****************************************************************************

#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Local helper for this lesson. There is no scene.wait(). The scene advances
//! by one period with step(dt). Its run(duration) repeats steps of 10 ms by
//! default and stops on error. Here we turn that error into a lesson failure.
//! Neither operation sleeps for the duration on the computer.
static void advanceScene(robotik::RobotScene& p_scene,
                         robotik::Seconds p_duration)
{
    if (p_scene.run(p_duration) != robotik::RobotRuntime::StepStatus::OK)
    {
        throw std::runtime_error("The robot stopped before the end");
    }
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the operator could supply both strings at startup. We have no
    // generated View to pass to simulate<View>(), so open the model and bind
    // the axis once. A missing name or a slide fails here, before any move.
    // For a slide use robotik::Length in place of robotik::Radians.
    auto const scene = robotik::require(
        robotik::RobotScene::open("robotik.robots.generic.arm6.robot_6axis"));
    auto const base = robotik::require(
        robotik::axis<robotik::Radians>(scene->robot().joints(), "joint1"));

    // Step 2: ask for 0.3 rad. The URDF gives joint1 a speed of 2 rad/s.
    // The default JointGains::speed_ratio is 0.5. The position reference
    // therefore advances at up to 1 rad/s. Actual speed depends on the motor.
    base.moveTo(0.3_rad);
    advanceScene(*scene, 4.0_s);
    bool right = base.hasReached(0.02_rad);
    std::cout << "moveTo: " << base.name() << " is at " << base.position()
              << '\n';

    // Step 3: a new reference at each step: 0.2 rad/s for 1 s. The motor adds no
    // speed limit, so the path must be smooth. If you stop giving references,
    // the joint brakes. Lesson 5 computes better paths.
    robotik::AngularVelocity const speed = 0.2_rad_per_s;
    robotik::Seconds const period = 0.01_s;
    robotik::Radians const from = base.position();
    for (int tick = 1; tick <= 100; ++tick)
    {
        base.follow(from + speed * period * tick, speed);
        advanceScene(*scene, period);
    }
    // End with a fixed target: the joint arrives there and stays.
    base.moveTo(from + 0.2_rad);
    advanceScene(*scene, 2.0_s);
    right = base.hasReached(0.02_rad) && right;
    std::cout << "follow: " << base.position() << '\n';

    // Step 4: a speed. The joint turns until the next command. Friction slows it:
    // the real speed is lower than the request. `hold` keeps the joint where it is
    // now: use it as a brake.
    robotik::Radians const before_spin = base.position();
    base.spin(0.5_rad_per_s);
    advanceScene(*scene, 1.0_s);
    std::cout << "spin: " << base.velocity() << ", request 0.5 rad/s\n";
    base.hold();
    advanceScene(*scene, 1.0_s);
    robotik::Radians const before_push = base.position();
    right = before_push > before_spin + 0.05_rad && right;

    // Step 5: a torque. No loop corrects the position or the speed. The
    // compensation of gravity stays active. `release` removes it too: the joint
    // is then free, and an arm falls.
    base.push(robotik::Torque(3.0));
    advanceScene(*scene, 0.5_s);
    base.hold();
    advanceScene(*scene, 1.0_s);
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
