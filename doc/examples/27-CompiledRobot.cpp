// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 27-CompiledRobot.cpp
//! The program of a robot in service: a Mecanum base whose wheels, joints and
//! limits are compiled in it. robotik-gen wrote generated/robots/MecanumBase.hpp from
//! the world file of the simulation, during the build. The program links
//! librobotik-runtime alone: no YAML, no simulator.
//!
//! It reads no file.
//!
//! A Mecanum base has four wheels with rollers. It can go forward, sideways and
//! turn. The program asks for a velocity of the base and prints the speed that
//! each wheel needs.
// ****************************************************************************

#include "generated/robots/MecanumBase.hpp"

#include <cstdio>
#include <cstdlib>
#include <memory>

using namespace robotik::literals;

// ****************************************************************************
//! Your motor driver goes here. This one has no motor: each wheel turns at once
//! at the speed of its command.
// ****************************************************************************
class NoMotor final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            bool const turns = p_io.mode(id) == robotik::JointMode::Velocity;
            p_io.measureJoint(
                id, p_io.position(id), turns ? p_io.target(id) : 0.0);
        }
    }
};

// -----------------------------------------------------------------------------
int main()
{
    // Step 1: make the robot. `create` is in the generated header. It adds the
    // model to the cell, then the actuator `drive` with the position of each
    // wheel, then your driver. It answers the robot by the names of its parts:
    // your editor proposes them, and a spelling mistake does not compile. This
    // program handles the errors without exception.
    robotik::RoboticCell cell;
    robotik::Result<robots::base::View> const made =
        robots::base::create(cell, std::make_unique<NoMotor>());
    if (!made)
    {
        std::fprintf(stderr, "%s\n", made.error().c_str());
        return EXIT_FAILURE;
    }
    robots::base::View const& base = made.value();

    // Step 2: start the equipment, as in lesson 24. `create` gives no power: you
    // choose this moment. A driver that does not answer is an error to report,
    // not an exception.
    if (robotik::Result<void> const started = cell.activate(); !started)
    {
        std::fprintf(stderr, "%s\n", started.error().c_str());
        return EXIT_FAILURE;
    }

    // Step 3: command the base, not its wheels: 0.3 m/s forward, 0.1 m/s to the
    // left, no turn. Then make one cycle of 1 ms, and read its status: the link with
    // the motors can be lost at any cycle.
    (void)base.drive().drive({ 0.3_mps, 0.1_mps, 0.0_rad_per_s });
    if (cell.step(0.001_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        std::fprintf(stderr, "The driver lost the robot\n");
        return EXIT_FAILURE;
    }

    // Step 4: read the speed of each wheel. The actuator calculated them from the
    // velocity of the base. To go to the left, the wheels of a diagonal turn
    // faster than the two others.
    robotik::AngularVelocity const front_left =
        base.front_left_joint().velocity();
    robotik::AngularVelocity const front_right =
        base.front_right_joint().velocity();
    robotik::AngularVelocity const rear_left =
        base.rear_left_joint().velocity();
    robotik::AngularVelocity const rear_right =
        base.rear_right_joint().velocity();
    std::printf("%.2f rad/s\n%.2f rad/s\n%.2f rad/s\n%.2f rad/s\n",
                front_left.value(),
                front_right.value(),
                rear_left.value(),
                rear_right.value());
    robotik::AngularVelocity const error(1e-9);
    bool const diagonal = robotik::isNear(front_left, rear_right, error) &&
                          robotik::isNear(front_right, rear_left, error) &&
                          front_right > front_left;
    cell.deactivate(); // The motors lose their power at a moment that you choose.
    return diagonal ? EXIT_SUCCESS : EXIT_FAILURE;
}
