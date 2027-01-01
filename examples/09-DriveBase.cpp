// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 09-DriveBase.cpp
//! Drive a mobile base to a wall, with a lidar and an odometry.
//!
//! An arm knows where it is: its base is fixed. A mobile robot must calculate
//! its position. The odometry adds the movements measured by the wheels. The
//! lidar measures the distance of the obstacles around the robot.
// ****************************************************************************

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Mobility/WheelOdometry.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>

using namespace robotik::literals;

//! A base with four Mecanum wheels, and a wall 2 m in front of it. The lidar is
//! above the base. It sends 91 beams on 90 degrees, 20 times per second.
static constexpr char const* BASE_AND_WALL = R"(
entities:
  - id: base
    use: robotik.robots.generic.holonomic.mecanum_base
    pose: { position: [0.0, 0.0, 0.1] }
    sensors:
      lidar: { type: range, parent: base_link, position: [0.0, 0.0, 0.3],
               beams: 91, fov: 90, max_range: 5, frequency: 20 }
  - id: wall
    type: prop
    shape: { type: box, size: [0.1, 4.0, 1.0] }
    pose: { position: [2.05, 0.0, 0.5] }
)";

// -----------------------------------------------------------------------------
//! @return The distance in front of the robot: the beam at the angle zero.
static double frontOf(robotik::RangeScanReading const& p_scan)
{
    double const beam = -p_scan.angle_min.value() / p_scan.increment.value();
    return static_cast<double>(
        p_scan.ranges.at(static_cast<std::size_t>(std::lround(beam))).value());
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: open the world, then find the devices of the robot. The four
        // wheels are one actuator: you command the base, not each wheel.
        std::unique_ptr<robotik::SimulatedCell> cell =
            robotik::require(robotik::SimulatedCell::open(
                robotik::require(robotik::parseWorld(BASE_AND_WALL))));
        robotik::Robot& robot = cell->robot();
        robotik::MobileBase& drive =
            robot.requireActuator<robotik::MobileBase>("drive");
        robotik::RangeScanner const& lidar =
            robot.requireSensor<robotik::RangeScanner>("lidar");

        // Step 2: the odometry starts where the robot is.
        robotik::WheelOdometry odometry;
        odometry.reset(cell->requirePose("base"));

        // Step 3: go forward and to the left at the same time. A Mecanum base can
        // do it. A base with two wheels cannot: `drive` returns the velocity
        // that the wheels can really give. Stop at 1 m from the wall.
        robotik::PlanarVelocity const wanted{ 0.4_mps, 0.1_mps, 0.0_rad_per_s };
        bool arrived = false;
        for (int tick = 0; tick < 1000 && !arrived; ++tick)
        {
            (void)drive.drive(wanted);
            cell->step(0.01_s);
            // Use the measured velocity, not the wanted one.
            odometry.update(drive.velocity(), 0.01_s);
            // Before the first scan, the reading is not valid.
            arrived = lidar.reading().valid && frontOf(lidar.reading()) <= 1.0;
        }

        // Step 4: brake, and wait until the base is still.
        drive.stop();
        for (int tick = 0; tick < 100; ++tick)
        {
            cell->step(0.01_s);
            odometry.update(drive.velocity(), 0.01_s);
        }

        // Step 5: compare the estimate with the true position of the simulator.
        // On a real floor the wheels slip and this error grows with the distance.
        robotik::Pose const truth = cell->requirePose("base");
        double const error = robotik::distance(odometry.pose(), truth).value();
        double const front = frontOf(lidar.reading());
        std::cout << "Position x " << truth.position.x << " m, y "
                  << truth.position.y << " m, wall at " << front
                  << " m, odometry error " << error << " m\n";
        bool const near_wall = front > 0.8 && front <= 1.0;
        return arrived && near_wall && error < 0.02 ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
