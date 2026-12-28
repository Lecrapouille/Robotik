// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CompiledRobot.cpp
//! The program of a robot in service: a Mecanum base whose wheels, joints and
//! limits are compiled in it. robotik-gen wrote robots/MecanumBase.hpp from
//! the world file of the simulation, during the build. The program links
//! librobotik-rt alone: no YAML, no simulator.
//!
//! Usage: robotik-example-compiled-robot <mecanum.urdf>
// ****************************************************************************

#include "robots/MecanumBase.hpp"

#include "RobotIK/Robot/RobotTeam.hpp"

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
int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::fprintf(stderr, "Usage: %s <mecanum.urdf>\n", argv[0]);
        return 1;
    }
    robotik::RobotTeam team;
    robotik::RobotRuntime& robot = team.addRobot(robots::base::ID, argv[1]);
    if (auto const done = robots::base::configure(robot); !done)
    {
        std::fprintf(stderr, "%s\n", done.error().c_str());
        return 1;
    }
    robot.connect(std::make_unique<NoMotor>());
    team.activate();

    auto& drive = robot.robot().requireActuator<robotik::MobileBase>("drive");
    (void)drive.drive({ 0.3_mps, 0.1_mps, 0.0_rad_per_s });
    team.step(0.001_s);

    std::array<robotik::AngularVelocity, 4> speeds{};
    drive.getLayout().toWheelSpeeds(drive.getCommand(), speeds);
    for (robotik::AngularVelocity const speed : speeds)
    {
        std::printf("%.2f rad/s\n", speed.value());
    }
    return 0;
}
