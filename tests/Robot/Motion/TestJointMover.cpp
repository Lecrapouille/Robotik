// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Motion/JointMover.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <vector>

using namespace robotik::literals;

//! Two joints of an arm.
static std::vector<robotik::JointId> const IDS{ 1U, 2U };

// ****************************************************************************
//! A six axis arm without a backend: its commands are read.
// ****************************************************************************
struct MoverBench
{
    robotik::RobotRuntime arm{ repoFile(
        "data/packs/robotik.robots.generic.arm6/robot_6axis.urdf") };
    robotik::JointSet& joints = arm.robot().joints();
    robotik::JointMover mover;

    MoverBench()
    {
        arm.hold();
        robotik::require(mover.prepare(joints, IDS));
    }
};

// ----------------------------------------------------------------------------
//! The same references as a move planned in a table.
TEST(JointMover, DoesTheMoveOfPlanJointMove)
{
    MoverBench direct;
    MoverBench table;
    std::vector<double> const goal{ 0.6, -0.4 };
    auto motion = robotik::planJointMove(
        table.joints,
        IDS,
        robotik::restingState(table.joints, IDS),
        goal,
        robotik::limitsOf(table.joints));
    ASSERT_TRUE(motion) << motion.error();
    robotik::MotionPlayer player;
    player.start(motion.take());
    ASSERT_TRUE(direct.mover.start(direct.joints, goal));
    bool moving = true;
    int steps = 0;
    while (moving && steps < 5000)
    {
        ++steps;
        moving = direct.mover.update(direct.joints, 0.01_s);
        EXPECT_EQ(moving, player.update(table.joints, 0.01_s));
        for (robotik::JointId const id : IDS)
        {
            EXPECT_NEAR(direct.joints.target(id), table.joints.target(id), 1e-4);
        }
    }
    EXPECT_GT(steps, 10);
    EXPECT_DOUBLE_EQ(direct.joints.target(1U), 0.6);
    EXPECT_DOUBLE_EQ(direct.joints.target(2U), -0.4);
    EXPECT_EQ(direct.joints.referenceVelocity(1U), 0.0);
    EXPECT_FALSE(direct.mover.update(direct.joints, 0.01_s)) << "it is over";
}

// ----------------------------------------------------------------------------
TEST(JointMover, ANewGoalContinuesTheMoveWithoutAJolt)
{
    MoverBench bench;
    ASSERT_TRUE(bench.mover.start(bench.joints, std::vector{ 0.8, 0.8 }));
    for (int i = 0; i < 40; ++i)
    {
        bench.mover.update(bench.joints, 0.01_s);
    }
    double const before = bench.joints.target(1U);
    double const speed = bench.joints.referenceVelocity(1U);
    ASSERT_GT(speed, 0.1);
    ASSERT_TRUE(bench.mover.start(bench.joints, std::vector{ -0.2, 0.8 }));
    bench.mover.update(bench.joints, 0.001_s);
    EXPECT_NEAR(bench.joints.referenceVelocity(1U), speed, 0.05);
    EXPECT_NEAR(bench.joints.target(1U), before + speed * 0.001, 1e-4);
}

// ----------------------------------------------------------------------------
TEST(JointMover, AWrongGoalChangesNothing)
{
    MoverBench bench;
    robotik::Result<void> const refused =
        bench.mover.start(bench.joints, std::vector{ 9.0, 0.0 });
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("joint_limit"), std::string::npos);
    EXPECT_FALSE(bench.mover.update(bench.joints, 0.01_s));
    EXPECT_DOUBLE_EQ(bench.joints.target(1U), 0.0);

    robotik::JointMover empty;
    EXPECT_FALSE(empty.start(bench.joints, std::vector{ 0.0 }));
    EXPECT_TRUE(empty.ids().empty());
    empty.stop(bench.joints);
}

// ----------------------------------------------------------------------------
TEST(JointMover, AJointThatDoesNotExistIsRefusedBeforeItIsRead)
{
    MoverBench bench;
    EXPECT_FALSE(bench.mover.prepare(bench.joints, { 1U, robotik::NO_JOINT }));
    EXPECT_TRUE(bench.mover.ids().empty());
    EXPECT_FALSE(bench.mover.start(bench.joints, std::vector{ 0.1, 0.1 }));
    EXPECT_FALSE(bench.mover.prepare(bench.joints, { 1U, 1U })) << "two times";
    EXPECT_TRUE(bench.mover.prepare(bench.joints, IDS));
}
