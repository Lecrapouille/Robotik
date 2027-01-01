// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 21-CustomBackend.cpp
//! Connect an ideal position servo to the runtime without a simulator.
//!
//! A backend connects the robot to its motors. The simulator is one backend, a
//! driver for real motors is another one. The lessons before do not change when
//! the backend changes: this is how a mission goes from simulation to hardware.
// ****************************************************************************

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <filesystem>
#include <memory>

using namespace robotik::literals;

// ****************************************************************************
//! Test double only. A hardware driver must read independent encoder samples.
// ****************************************************************************
class IdealServo final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    // Called once, when the robot is connected. Open the bus of the motors here.
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    // Called when a new run starts.
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    // First half of a cycle: send the commands to the motors.
    // There is no transport. The command remains in the shared I/O buffer.
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}

    // -----------------------------------------------------------------------------
    // Second half of a cycle: write the measures of the encoders. Here each joint
    // is at once at its target. A cycle must not throw: see noexcept.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
    }
};

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: a cell without simulator, and a robot from its URDF file.
        robotik::RoboticCell cell;
        robotik::RobotRuntime& arm = cell.addRobot(
            "arm",
            std::filesystem::path(
                "data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));

        // Step 2: connect the driver, then start the equipment.
        arm.connect(std::make_unique<IdealServo>());
        robotik::require(cell.activate());

        // Step 3: command the joint exactly as in lesson 1, then make one cycle.
        // `step` calls `write`, then `read`. It answers a status: a real driver
        // can lose its link.
        robotik::JointSet& joints = arm.robot().joints();
        robotik::Revolute const joint = joints.requireRevolute("joint2");
        joints.moveTo(joint, 0.3_rad);
        if (cell.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            std::cerr << "Driver unavailable\n";
            return EXIT_FAILURE;
        }

        // Step 4: one cycle is enough, because this servo is ideal. The simulated
        // motor of lesson 1 needs time.
        double const measured = joints.position(joint).value();
        std::cout << "Ideal joint2 measurement: " << measured << " rad\n";
        return std::abs(measured - 0.3) < 1e-9 ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
