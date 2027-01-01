// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 07-MoveStraight.cpp
//! Move the tool along a straight line, then compare with a joint move.
//!
//! When the joints go to their targets, the tool follows a curve (a joint move,
//! MoveJ on an industrial robot). It is quick, and good in free space. To weld,
//! to glue or to take an object, the tool must follow a line (a linear move,
//! MoveL). The planner then calculates the joints for many points of the line.
// ****************************************************************************

#include "RobotIK/Robot/Motion/MotionLimits.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Plays a planned move. The line of this lesson is parallel to the Y axis, so
//! the distance to the line depends on X and Z only.
//! @param p_start A point of the line.
//! @return The largest distance between the tool and the line, in metres.
static double play(robotik::RobotScene& p_arm,
                   robotik::Motion p_motion,
                   robotik::Vector3 const& p_start)
{
    robotik::Robot& robot = p_arm.robot();
    // The position of the tool is read at each step: find the link once, by its
    // name, and keep the handle. The loop then makes no search.
    robotik::LinkRef const tool = robot.requireLink(robot.tool());
    robotik::MotionPlayer player;
    player.start(std::move(p_motion));

    double worst = 0.0;
    bool playing = true;
    // After the last reference, 0.5 s more: the motors finish the movement.
    for (int rest = 0; rest < 50; rest += playing ? 0 : 1)
    {
        playing = player.update(robot.joints(), 0.01_s);
        if (p_arm.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
        {
            throw std::runtime_error("The robot stopped before the end");
        }
        robotik::Vector3 const point = robot.framePose(tool).position;
        worst =
            std::max(worst, std::hypot(point.x - p_start.x, point.z - p_start.z));
    }
    return worst;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        std::unique_ptr<robotik::RobotScene> arm =
            robotik::require(robotik::RobotScene::open(
                "robotik.robots.generic.arm6.robot_6axis"));
        robotik::Robot& robot = arm->robot();
        robotik::JointSet& joints = robot.joints();

        // Step 1: start with a bent arm, tool down. A straight arm cannot move
        // its tool in all the directions: this is a singular posture, and the
        // planner refuses a line that comes too close to one.
        robotik::JointPosture bent;
        bent.set("joint2", 0.3_rad);
        bent.set("joint3", 1.3_rad);
        bent.set("joint5", 1.54_rad);
        arm->runtime().hold(bent);
        std::vector<double> const first(joints.positions().begin(),
                                        joints.positions().end());

        // Step 2: the goal is 30 cm to the left, with the same orientation.
        robotik::Pose const start = robot.requireFramePose(robot.tool());
        robotik::Pose goal = start;
        goal.position.y += 0.3;

        // Step 3: the limits. `limitsOf` reads those of the joints. On a line you
        // also choose the speed of the tool. `speed_scale` slows the whole move,
        // as the speed button of an industrial robot: use it for a first test.
        robotik::MotionLimits limits = robotik::limitsOf(joints);
        limits.tool_speed = 0.2_mps;
        limits.speed_scale = 1.0;

        // Step 4: plan the line, then play it. `restingState` says that the arm
        // starts without speed. The plan can fail (a point out of reach): the
        // robot then does not move.
        robotik::Motion line = robotik::require(robotik::planLinearMove(
            robot, robotik::restingState(joints), robot.tool(), goal, limits));
        double const line_time = line.duration.value();
        double const line_error = play(*arm, std::move(line), start.position);
        double const missed =
            robotik::distance(robot.requireFramePose(robot.tool()), goal).value();
        std::cout << "MoveL: " << line_time << " s, " << line_error * 1000.0
                  << " mm from the line, " << missed * 1000.0
                  << " mm from the goal\n";

        // Step 5: go back to the first angles with a joint move. The two ends are
        // the same, but the tool leaves the line between them.
        robotik::Motion curve = robotik::require(robotik::planJointMove(
            joints, robotik::restingState(joints), first, limits));
        double const curve_time = curve.duration.value();
        double const curve_error = play(*arm, std::move(curve), start.position);
        std::cout << "MoveJ: " << curve_time << " s, " << curve_error * 1000.0
                  << " mm from the line\n";

        // The friction of the motors gives an error of a few millimetres.
        bool const straight = line_error < 0.01 && missed < 0.01;
        return straight && curve_error > 2.0 * line_error ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
