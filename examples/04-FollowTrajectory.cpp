// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 04-FollowTrajectory.cpp
//! Plan two moves once and play their joint targets at a fixed period.
//!
//! In lesson 1 you gave one target after the other. A trajectory is a list of
//! postures (waypoints) with the time to go to each one. The player calculates
//! smooth moves between them, then gives the motors a reference at each step.
// ****************************************************************************

#include "RobotIK/Robot/TrajectoryPlayer.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <algorithm>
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
        // Load the arm with its physics (see lesson 1).
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));

        robotik::Robot& robot = arm->robot();
        robotik::Revolute const joint = robot.joints().requireRevolute("joint2");

        // Each waypoint has a label for messages, a posture and a duration.
        // Without a duration, the player uses the speed limits of the joints.
        robotik::JointTrajectory path;
        path.waypoints = {
            { "raise", { .angles = { { "joint2", 0.3_rad } } }, 1.0_s },
            { "lower", { .angles = { { "joint2", 0.1_rad } } }, 1.0_s }
        };

        // Plan both moves now, before the loop: the calculation is long compared
        // with a step. `false` means: do not start again after the last waypoint.
        // If the plan fails, the robot does not move.
        robotik::TrajectoryPlayer player;
        if (!player.play(robot, path, false))
        {
            std::cerr << player.error() << '\n';
            return 1;
        }

        // The control loop: 10 ms for each turn, 10 s at most. First the player
        // writes the reference (way 5 of lesson 1), then the robot makes a step.
        // The order is important: a step uses the last command.
        double peak = 0.0;
        for (int tick = 0; tick < 1000; ++tick)
        {
            player.update(robot, 0.01_s);
            if (arm->step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                return 1;
            }

            // Keep the highest angle: it proves that the arm visited "raise".
            double const measured = robot.joints().position(joint).value();
            peak = std::max(peak, measured);

            // The player stops after its last reference. The motor is a little
            // late, so wait until the measured angle is also at the target.
            if (!player.isPlaying() && std::abs(measured - 0.1) <= 0.02)
            {
                std::cout << "Peak " << peak << " rad, final " << measured << " rad\n";
                return peak > 0.25 ? 0 : 2;
            }
        }
        std::cerr << "Trajectory did not settle in 10 s\n";
        return 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
