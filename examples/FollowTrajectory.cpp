// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file FollowTrajectory.cpp
//! Plan two moves once and play their joint targets at a fixed period.
// ****************************************************************************

#include "RobotIK/Robot/TrajectoryPlayer.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        auto arm = robotik::require(robotik::StandaloneRobot::open(
            "robotik.robots.generic.arm6.robot_6axis"));

        auto& robot = arm.robot();
        auto const joint = robot.getJoints().requireRevolute("joint2");
        robotik::JointTrajectory path;
        path.waypoints = {
            { "raise", { .angles = { { "joint2", 0.3_rad } } }, 1.0_s },
            { "lower", { .angles = { { "joint2", 0.1_rad } } }, 1.0_s }
        };

        // Plan both segments before entering the control loop.
        robotik::TrajectoryPlayer player;
        if (!player.play(robot, path, false))
        {
            std::cerr << player.getError() << '\n';
            return 1;
        }

        // Playback ends when the final command is sent. Give the motor time to settle.
        double peak = 0.0;
        for (int tick = 0; tick < 1000; ++tick)
        {
            player.update(robot, 0.01_s);
            if (arm.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                return 1;
            }
            double const measured = robot.getJoints().getPosition(joint).value();
            peak = std::max(peak, measured);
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
