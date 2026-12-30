// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Motion/Servo.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <numbers>
#include <optional>
#include <vector>

// -----------------------------------------------------------------------------
TEST(Servo, ClampsProgressAndKeepsTheMidpoint)
{
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(-0.2), 0.0);
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(0.0), 0.0);
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(0.25), 0.103515625);
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(0.5), 0.5);
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(1.0), 1.0);
    EXPECT_DOUBLE_EQ(robotik::minimumJerk(1.2), 1.0);
}

// -----------------------------------------------------------------------------
TEST(PlanarVelocity, ConvertsWorldVelocityToBodyAxesWithoutChangingTurnRate)
{
    auto const yaw = robotik::Radians(std::numbers::pi / 2.0);
    auto const command =
        robotik::toBaseVelocity(yaw,
                                robotik::LinearVelocity(0.4),
                                robotik::LinearVelocity(0.3),
                                robotik::AngularVelocity(-0.2));
    EXPECT_NEAR(command.forward.value(), 0.3, 1e-12);
    EXPECT_NEAR(command.lateral.value(), -0.4, 1e-12);
    EXPECT_DOUBLE_EQ(command.yaw.value(), -0.2);
}

// -----------------------------------------------------------------------------
//! The target of every joint now.
static std::vector<double> targetsOf(robotik::Robot const& p_robot)
{
    std::vector<double> targets;
    for (robotik::JointId id = 0; id < p_robot.joints().countJoints(); ++id)
    {
        targets.push_back(p_robot.joints().target(id));
    }
    return targets;
}

// -----------------------------------------------------------------------------
TEST(Servo, ATargetOutOfReachCommandsNothing)
{
    auto const arm = robotik::require(robotik::RobotScene::open(
        "robotik.robots.generic.arm6.robot_6axis",
        { .home = { .angles = { { "joint3", robotik::Radians(1.3) } } },
          .physics = std::nullopt }));
    robotik::Robot& robot = arm->robot();
    robotik::Pose target = robot.requireFramePose(robot.tool());
    target.position.z += 0.05;
    std::vector<double> const before = targetsOf(robot);
    EXPECT_TRUE(robotik::servoTool(robot, target));
    std::vector<double> const near = targetsOf(robot);
    EXPECT_NE(near, before);

    target.position.x += 50.0;
    EXPECT_FALSE(robotik::servoTool(robot, target));
    EXPECT_EQ(targetsOf(robot), near);
}
