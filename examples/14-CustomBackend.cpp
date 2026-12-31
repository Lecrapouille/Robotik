// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 14-CustomBackend.cpp
//! Connect an ideal position servo to the runtime without a simulator.
// ****************************************************************************

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <cmath>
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
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    // There is no transport. The command remains in the shared I/O buffer.
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}

    // -----------------------------------------------------------------------------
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
        robotik::RoboticCell cell;
        auto& arm = cell.addRobot(
            "arm", std::filesystem::path("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf"));
        arm.connect(std::make_unique<IdealServo>());
        robotik::require(cell.activate());

        // Even an ideal driver must pass through the cell's write and read cycle.
        auto& joints = arm.robot().joints();
        auto const joint = joints.requireRevolute("joint2");
        joints.moveTo(joint, 0.3_rad);
        if (cell.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            std::cerr << "Driver unavailable\n";
            return 1;
        }
        double const measured = joints.position(joint).value();
        std::cout << "Ideal joint2 measurement: " << measured << " rad\n";
        return std::abs(measured - 0.3) < 1e-9 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
