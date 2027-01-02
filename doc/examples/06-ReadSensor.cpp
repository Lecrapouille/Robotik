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

#include "generated/Arm6.hpp"

#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example(int p_argc, char* p_argv[])
{
    // Step 1: describe the sensor. It is fixed on the last link of the arm.
    // It measures 100 times per second and its data arrive 20 ms later.
    robotik::ImuDesc config;
    config.parent = "link6";
    config.frequency = robotik::Frequency(100.0);
    config.latency = 0.02_s;

    // Step 2: the arm model has no IMU. Unlike the default simulate<View>()
    // in lesson 1, this setup adds one in C++. You cannot add a device to an
    // active robot, so `open` calls the `devices` function before the start.
    auto const scene = robotik::require(robotik::RobotScene::open(
        robots::arm6::MODEL,
        { .devices = [&config](robotik::RobotRuntime& p_robot)
          { p_robot.addSensor<robotik::Imu>("imu", config); } }));

    // Step 3: find the sensor by its type and its name. It is read only. When the
    // sensor is in the world file of the robot, the build gives it a name as it
    // does for a joint: see lesson 9.
    robotik::Imu const& imu = scene->robot().requireSensor<robotik::Imu>("imu");

    // Step 4: wait for the first value. The sensor measures at 10 ms, and the
    // value arrives 20 ms later, at 30 ms. Before that, `valid` is false:
    // the reading contains zeros, not a measure.
    for (int tick = 1; tick <= 3; ++tick)
    {
        if (scene->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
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
    robotik::Seconds const start = scene->runtime().time();
    robotik::Seconds const age = robotik::age(imu.reading(), start);
    bool const delayed =
        robotik::isNear(age, config.latency, robotik::Seconds(1e-9)) &&
        !robotik::isFresh(imu.reading(), start, 0.01_s);
    std::cout << "Age of the first value: " << age.value() << " s\n";

    // Step 6: turn the base of the arm by 0.6 rad. The arm points up, so the
    // axis of the base and the Z axis of the IMU are parallel: the turn rate
    // of the IMU about Z must be the speed of joint1.
    auto const arm = robotik::require(robots::arm6::view(scene->robot()));
    auto const base = arm.waist();
    auto const from = base.position();
    base.moveTo(0.6_rad);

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
    robotik::Radians turned{};
    robotik::Seconds last = imu.reading().stamp;
    for (int tick = 0; tick < 300; ++tick)
    {
        if (scene->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            return EXIT_FAILURE;
        }
        robotik::ImuReading const& reading = imu.reading();
        auto const rate = reading.angular_velocity.z;
        turned += rate * (reading.stamp - last);
        last = reading.stamp;
        csv << scene->runtime().time().value() << ',' << base.position().value()
            << ',' << base.velocity().value() << ',' << reading.stamp.value()
            << ',' << rate.value() << ',' << turned.value() << ','
            << reading.acceleration.z.value() << '\n';
    }

    // Step 8: check. The movement is finished for a long time, so the delay
    // of 20 ms has no effect on the sum. On a real IMU the noise makes this
    // sum drift slowly: this is why a robot combines several sensors.
    auto const measured = base.position() - from;
    // An IMU at rest feels its support: +9.81 m/s² to the top, not zero.
    auto const gravity = imu.reading().acceleration.z;
    std::cout << "Encoder: " << measured << ", IMU: " << turned
              << ", acceleration Z at rest: " << gravity << '\n'
              << "Record: " << file.string() << '\n';
    bool const moved = robotik::isNear(measured, 0.6_rad, 0.02_rad);
    bool const agree = robotik::isNear(measured, turned, 0.01_rad);
    bool const still = robotik::isNear(gravity,
                                       robotik::LinearAcceleration(9.81),
                                       robotik::LinearAcceleration(0.1));
    return delayed && moved && agree && still ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    return lesson::run(example, p_argc, p_argv);
}
