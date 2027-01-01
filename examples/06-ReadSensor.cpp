// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 06-ReadSensor.cpp
//! Turn the arm and compare what the IMU feels with what the encoder measures.
//!
//! An IMU (inertial measurement unit) measures accelerations and turn rates.
//! The encoder of a joint measures its angle. Two sensors that see the same
//! movement must agree: this is a good test of a new robot.
//!
//! A real sensor needs time to send its data, so a value describes the past.
//! The program also measures this delay.
//!
//! Give a folder as argument to choose where the CSV file goes.
// ****************************************************************************

#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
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
                return EXIT_FAILURE;
            }
            if (imu.reading().valid != (tick == 3))
            {
                std::cerr << "Unexpected IMU availability at tick " << tick << '\n';
                return EXIT_FAILURE;
            }
        }

        // Step 5: compare the time of the measure (its stamp) with the time of
        // the robot. The value is valid, but it is 20 ms old. `isFresh` tests
        // both conditions: a controller that accepts 10 ms must refuse it.
        robotik::Seconds const start = arm->runtime().time();
        robotik::Seconds const age = robotik::age(imu.reading(), start);
        bool const delayed = std::abs(age.value() - 0.02) < 1e-9 &&
                             !robotik::isFresh(imu.reading(), start, 0.01_s);
        std::cout << "Age of the first value: " << age.value() << " s\n";

        // Step 6: turn the base of the arm by 0.6 rad. The arm points up, so the
        // axis of the base and the Z axis of the IMU are parallel: the turn rate
        // of the IMU about Z must be the speed of joint1.
        robotik::JointSet& joints = arm->robot().joints();
        robotik::Revolute const base = joints.requireRevolute("joint1");
        double const from = joints.position(base).value();
        joints.moveTo(base, 0.6_rad);

        std::filesystem::path const folder =
            p_argc == 2 ? std::filesystem::path(p_argv[1])
                        : std::filesystem::temp_directory_path();
        std::filesystem::path const file = folder / "imu.csv";
        std::ofstream csv(file);
        csv << "time_s,joint1_rad,joint1_rad_s,gyro_stamp_s,gyro_z_rad_s,"
               "gyro_angle_rad,acceleration_z_m_s2\n";

        // Step 7: add the turn rates to find the angle. Each value is a rate
        // during the time since the value before. The stamp gives this time: do
        // not use the time of arrival.
        double turned = 0.0;
        robotik::Seconds last = imu.reading().stamp;
        for (int tick = 0; tick < 300; ++tick)
        {
            if (arm->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                return EXIT_FAILURE;
            }
            robotik::ImuReading const& reading = imu.reading();
            double const rate = reading.angular_velocity.z.value();
            turned += rate * (reading.stamp - last).value();
            last = reading.stamp;
            csv << arm->runtime().time().value() << ','
                << joints.position(base).value() << ','
                << joints.velocity(base).value() << ',' << reading.stamp.value()
                << ',' << rate << ',' << turned << ','
                << reading.acceleration.z.value() << '\n';
        }

        // Step 8: check. The movement is finished for a long time, so the delay
        // of 20 ms has no effect on the sum. On a real IMU the noise makes this
        // sum drift slowly: this is why a robot combines several sensors.
        double const measured = joints.position(base).value() - from;
        // An IMU at rest feels its support: +9.81 m/s² to the top, not zero.
        double const gravity = imu.reading().acceleration.z.value();
        std::cout << "Encoder: " << measured << " rad, IMU: " << turned
                  << " rad, acceleration Z at rest: " << gravity << " m/s^2\n"
                  << "Record: " << file.string() << '\n';
        bool const moved = std::abs(measured - 0.6) <= 0.02;
        bool const agree = std::abs(measured - turned) <= 0.01;
        bool const still = std::abs(gravity - 9.81) <= 0.1;
        return delayed && moved && agree && still ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
