// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 05-ReadSensor.cpp
//! Distinguish capture time from delivery time on a simulated IMU.
// ****************************************************************************

#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        robotik::ImuDesc config;
        config.parent = "link6";
        config.frequency = robotik::Frequency(100.0);
        config.latency = 0.02_s;
        auto arm = robotik::require(robotik::RobotScene::open(
            "robotik.robots.generic.arm6.robot_6axis",
            { .devices = [&config](robotik::RobotRuntime& p_robot)
              { p_robot.addSensor<robotik::Imu>("imu", config); } }));
        auto const& imu = arm->robot().requireSensor<robotik::Imu>("imu");

        // A 100 Hz device samples at 10 ms. Its first sample arrives at 30 ms.
        for (int tick = 1; tick <= 3; ++tick)
        {
            if (arm->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                return 1;
            }
            auto const& reading = imu.reading();
            if (reading.valid != (tick == 3))
            {
                std::cerr << "Unexpected IMU availability at tick " << tick << '\n';
                return 2;
            }
        }

        // Valid data can still be too old for a controller with a 10 ms budget.
        auto const& sample = imu.reading();
        auto const now = arm->runtime().time();
        auto const age = robotik::age(sample, now);
        std::cout << "Acceleration Z: " << sample.acceleration.z.value()
                  << " m/s^2, age: " << age.value() << " s\n";
        bool const delayed = std::abs(age.value() - 0.02) < 1e-9;
        return delayed && !robotik::isFresh(sample, now, 0.01_s) ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
