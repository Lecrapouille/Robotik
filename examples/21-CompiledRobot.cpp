// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 21-CompiledRobot.cpp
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

#include <array>
#include <cstdio>
#include <memory>

using namespace robotik::literals;

// ****************************************************************************
//! Your motor driver goes here. This one has no motor: it gives the commands
//! back as measures.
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
    void read(robotik::RobotIo&) noexcept override {}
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
        return 1;
    }

    // Step 3: connect the driver and start the equipment, as in lesson 20.
    robot.connect(std::make_unique<NoMotor>());
    robotik::require(cell.activate());

    // Step 4: command the base, not its wheels: 0.3 m/s forward, 0.1 m/s to the
    // left, no turn. Then make one cycle of 1 ms.
    robotik::MobileBase& drive =
        robot.robot().requireActuator<robotik::MobileBase>("drive");
    (void)drive.drive({ 0.3_mps, 0.1_mps, 0.0_rad_per_s });
    cell.step(0.001_s);

    // Step 5: the layout of the wheels converts the velocity of the base into the
    // speed of each wheel.
    std::array<robotik::AngularVelocity, 4> speeds{};
    drive.layout().toWheelSpeeds(drive.command(), speeds);
    for (robotik::AngularVelocity const speed : speeds)
    {
        std::printf("%.2f rad/s\n", speed.value());
    }
    return 0;
}
