// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 24-CustomBackend.cpp
//! Connect an ideal position servo to the runtime without a simulator.
//!
//! A backend connects the robot to its motors. The simulator is one backend, a
//! driver for real motors is another one. The lessons before do not change when
//! the backend changes: this is how a mission goes from simulation to hardware.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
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
static int example()
{
    // Step 1: a cell without simulator. `create` adds the robot with its model
    // and your driver. The model is in the program: it reads no file.
    robotik::RoboticCell cell;
    robots::arm6::View const arm = robotik::require(
        robots::arm6::create(cell, std::make_unique<IdealServo>()));

    // Step 2: start the equipment.
    robotik::require(cell.activate());

    // Step 3: command the joint exactly as in lesson 2, then make one cycle.
    // `step` calls `write`, then `read`. It answers a status: a real driver
    // can lose its link.
    arm.shoulder().moveTo(0.3_rad);
    if (cell.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        std::cerr << "Driver unavailable\n";
        return EXIT_FAILURE;
    }

    // Step 4: one cycle is enough, because this servo is ideal. The simulated
    // motor of lesson 2 needs time.
    robotik::Radians const measured = arm.shoulder().position();
    std::cout << "Ideal shoulder measurement: " << measured << '\n';
    return robotik::isNear(measured, 0.3_rad, robotik::Radians(1e-9))
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
