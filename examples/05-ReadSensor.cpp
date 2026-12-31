// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 05-ReadSensor.cpp
//! Distinguish capture time from delivery time on a simulated IMU.
//!
//! An IMU (inertial measurement unit) measures accelerations and turn rates.
//! A real sensor needs time to send its data: a value describes the past. This
//! program measures this delay and refuses a value that is too old.
// ****************************************************************************

#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <exception>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: describe the sensor. It is fixed on the last link of the arm.
        // It measures 100 times per second and its data arrive 20 ms later.
        robotik::ImuDesc config;
        config.parent = "link6";
        config.frequency = robotik::Frequency(100.0);
        config.latency = 0.02_s;

        // Step 2: open the robot with this sensor. You cannot add a device to an
        // active robot, so `open` calls the `devices` function before the start.
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis",
                { .devices = [&config](robotik::RobotRuntime& p_robot)
                  { p_robot.addSensor<robotik::Imu>("imu", config); } }));

        // Step 3: find the sensor by its type and its name. It is read only.
        robotik::Imu const& imu = arm->robot().requireSensor<robotik::Imu>("imu");

        // Step 4: wait for the first value. The sensor measures at 10 ms, and the
        // value arrives 20 ms later, at 30 ms. Before that, `valid` is false:
        // the reading contains zeros, not a measure.
        for (int tick = 1; tick <= 3; ++tick)
        {
            if (arm->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                return 1;
            }
            robotik::ImuReading const& reading = imu.reading();
            if (reading.valid != (tick == 3))
            {
                std::cerr << "Unexpected IMU availability at tick " << tick << '\n';
                return 2;
            }
        }

        // Step 5: compare the time of the measure (its stamp) with the time of
        // the robot. The value is valid, but it is 20 ms old.
        robotik::ImuReading const& sample = imu.reading();
        robotik::Seconds const now = arm->runtime().time();
        robotik::Seconds const age = robotik::age(sample, now);
        std::cout << "Acceleration Z: " << sample.acceleration.z.value()
                  << " m/s^2, age: " << age.value() << " s\n";

        // `isFresh` tests both conditions: valid, and not older than a limit.
        // A controller that accepts 10 ms must refuse this value.
        bool const delayed = std::abs(age.value() - 0.02) < 1e-9;
        return delayed && !robotik::isFresh(sample, now, 0.01_s) ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
