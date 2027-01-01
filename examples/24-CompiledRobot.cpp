// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 24-CompiledRobot.cpp
//! The program of a robot in service: a Mecanum base whose wheels, joints and
//! limits are compiled in it. robotik-gen wrote robots/MecanumBase.hpp from
//! the world file of the simulation, during the build. The program links
//! librobotik-runtime alone: no YAML, no simulator.
//!
//! It reads no file.
//!
//! A Mecanum base has four wheels with rollers. It can go forward, sideways and
//! turn. The program asks for a velocity of the base and prints the speed that
//! each wheel needs.
// ****************************************************************************

#include "robots/MecanumBase.hpp"

#include "RobotIK/Robot/RoboticCell.hpp"

#include <cmath>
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
    // Step 1: the model of the robot is a text in the generated header.
    robotik::RoboticCell cell;
    robotik::RobotRuntime& robot = cell.addRobot(
        robots::base::ID, robotik::Urdf{ robots::base::URDF });

    // Step 2: `configure` is generated too. It adds the actuator `drive` with the
    // position of each wheel. This program handles the error without exception.
    if (robotik::Result<void> const done = robots::base::configure(robot); !done)
    {
        std::fprintf(stderr, "%s\n", done.error().c_str());
        return EXIT_FAILURE;
    }

    // Step 3: find the joints. `Joints` and `bind` are generated from the model:
    // one handle for each joint, with its name as a field. Your editor proposes
    // the names, and a spelling mistake does not compile. `bind` checks that this
    // robot has these joints: call it once, before the movement.
    robotik::Result<robots::base::Joints> const bound =
        robots::base::bind(robot.robot().joints());
    if (!bound)
    {
        std::fprintf(stderr, "%s\n", bound.error().c_str());
        return EXIT_FAILURE;
    }
    robots::base::Joints const& wheels = bound.value();

    // Step 4: connect the driver and start the equipment, as in lesson 21.
    robot.connect(std::make_unique<NoMotor>());
    // A driver that does not answer is an error to report, not an exception.
    if (robotik::Result<void> const started = cell.activate(); !started)
    {
        std::fprintf(stderr, "%s\n", started.error().c_str());
        return EXIT_FAILURE;
    }

    // Step 5: command the base, not its wheels: 0.3 m/s forward, 0.1 m/s to the
    // left, no turn. Then make one cycle of 1 ms, and read its status: the link with
    // the motors can be lost at any cycle.
    robotik::MobileBase& drive =
        robot.robot().requireActuator<robotik::MobileBase>("drive");
    (void)drive.drive({ 0.3_mps, 0.1_mps, 0.0_rad_per_s });
    if (cell.step(0.001_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        std::fprintf(stderr, "The driver lost the robot\n");
        return EXIT_FAILURE;
    }

    // Step 6: read the speed of each wheel. The actuator calculated them from the
    // velocity of the base. To go to the left, the wheels of a diagonal turn
    // faster than the two others.
    robotik::JointSet const& joints = robot.robot().joints();
    double const front_left = joints.velocity(wheels.front_left_joint).value();
    double const front_right = joints.velocity(wheels.front_right_joint).value();
    double const rear_left = joints.velocity(wheels.rear_left_joint).value();
    double const rear_right = joints.velocity(wheels.rear_right_joint).value();
    std::printf("%.2f rad/s\n%.2f rad/s\n%.2f rad/s\n%.2f rad/s\n",
                front_left,
                front_right,
                rear_left,
                rear_right);
    bool const diagonal = std::abs(front_left - rear_right) < 1e-9 &&
                          std::abs(front_right - rear_left) < 1e-9 &&
                          front_right > front_left;
    return diagonal ? EXIT_SUCCESS : EXIT_FAILURE;
}
