// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "runtime/Robot/JointInternals.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Three turning joints in [-3, 3] rad, with all their limits.
static robotik::JointSet threeJoints()
{
    robotik::JointSet joints;
    for (int i = 0; i < 3; ++i)
    {
        robotik::RevoluteLimits limits;
        limits.lower = -3.0_rad;
        limits.upper = 3.0_rad;
        limits.velocity = robotik::AngularVelocity(1.5);
        limits.acceleration = robotik::AngularAcceleration(4.0);
        limits.jerk = robotik::AngularJerk(40.0);
        (void)robotik::JointInternals::add(joints, "joint" + std::to_string(i), limits);
    }
    return joints;
}

// -----------------------------------------------------------------------------
//! A move of the three joints from rest.
static robotik::Motion plannedMove(robotik::JointSet const& p_joints)
{
    std::vector<double> const goal{ 0.8, -0.5, 0.3 };
    return robotik::require(
        robotik::planJointMove(p_joints,
                               robotik::restingState(p_joints),
                               goal,
                               robotik::limitsOf(p_joints)));
}

// -----------------------------------------------------------------------------
TEST(MotionPlayer, UpdateReusesItsBuffers)
{
    robotik::JointSet joints = threeJoints();
    robotik::MotionPlayer player;
    player.start(plannedMove(joints));
    ASSERT_TRUE(player.update(joints, 0.004_s));
    // After the first step, the state keeps its memory: no allocation in
    // the control loop.
    double const* position = player.state().position.data();
    double const* velocity = player.state().velocity.data();
    double const* acceleration = player.state().acceleration.data();
    double const* table = player.motion().positions.data();
    while (player.update(joints, 0.004_s))
    {
        ASSERT_EQ(player.state().position.data(), position);
        ASSERT_EQ(player.state().velocity.data(), velocity);
        ASSERT_EQ(player.state().acceleration.data(), acceleration);
        ASSERT_EQ(player.motion().positions.data(), table);
    }
}

// -----------------------------------------------------------------------------
TEST(MotionPlayer, TwoRunsGiveTheSameReferences)
{
    auto run = []()
    {
        robotik::JointSet joints = threeJoints();
        robotik::MotionPlayer player;
        player.start(plannedMove(joints));
        std::vector<double> references;
        while (player.update(joints, 0.004_s))
        {
            for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
            {
                references.push_back(joints.target(id));
                references.push_back(joints.referenceVelocity(id));
            }
        }
        return references;
    };
    std::vector<double> const first = run();
    EXPECT_FALSE(first.empty());
    EXPECT_EQ(first, run());
}

// -----------------------------------------------------------------------------
TEST(Joints, ATrackedJointWithoutNewReferenceBrakesUnderItsLimit)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(2.0);
    limits.acceleration = robotik::AngularAcceleration(4.0);
    robotik::Revolute const joint = robotik::JointInternals::add(joints, "joint", limits);
    // A reference every 10 ms at 1 rad/s, five control steps each.
    double position = 0.0;
    for (int step = 0; step < 10; ++step)
    {
        position += 0.01;
        joints.follow(joint.id(), position, 1.0);
        for (int k = 0; k < 5; ++k)
        {
            robotik::JointInternals::control(joints, 0.002_s);
        }
    }
    EXPECT_DOUBLE_EQ(joints.referenceVelocity(joint.id()), 1.0);
    // No more reference (a move that ended in its zone): the joint brakes
    // to zero speed under 4 rad/s², going on forward, and stays there.
    double speed = joints.referenceVelocity(joint.id());
    double reference = joints.target(joint.id());
    for (int k = 0; k < 200; ++k)
    {
        robotik::JointInternals::control(joints, 0.002_s);
        double const now = joints.referenceVelocity(joint.id());
        EXPECT_LE(speed - now, 4.0 * 0.002 + 1e-12);
        EXPECT_GE(now, 0.0);
        EXPECT_GE(joints.target(joint.id()), reference);
        EXPECT_GE(joints.referenceAcceleration(joint.id()), -4.0 - 1e-9);
        speed = now;
        reference = joints.target(joint.id());
    }
    EXPECT_EQ(joints.referenceVelocity(joint.id()), 0.0);
    EXPECT_EQ(joints.referenceAcceleration(joint.id()), 0.0);
    // 1 rad/s braked at 4 rad/s²: 0.125 rad more.
    EXPECT_NEAR(joints.target(joint.id()), position + 0.125, 0.01);
}

// -----------------------------------------------------------------------------
TEST(Joints, ATrackedJointFedAtEachStepDoesNotBrake)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.acceleration = robotik::AngularAcceleration(4.0);
    robotik::Revolute const joint = robotik::JointInternals::add(joints, "joint", limits);
    for (int step = 0; step < 20; ++step)
    {
        joints.follow(joint.id(), 0.01 * step, 1.0);
        for (int k = 0; k < 5; ++k)
        {
            robotik::JointInternals::control(joints, 0.002_s);
            ASSERT_DOUBLE_EQ(joints.referenceVelocity(joint.id()), 1.0);
            ASSERT_DOUBLE_EQ(joints.target(joint.id()), 0.01 * step);
        }
    }
}

// -----------------------------------------------------------------------------
//! Largest error of joint 0 of the arm on a ramp at 0.3 rad/s, measured
//! from 0.5 s to 1.9 s: in track mode or in position mode.
static double rampError(bool p_track)
{
    auto arm =
        robotik::require(robotik::RobotScene::open(
            "robotik.robots.generic.arm6.robot_6axis"));
    robotik::JointSet& joints = arm->robot().joints();
    double const speed = 0.3;
    double const start = joints.position(0);
    double worst = 0.0;
    for (int i = 1; i <= 200; ++i)
    {
        double const t = 0.01 * i;
        if (p_track)
        {
            joints.follow(0, start + speed * t, speed);
        }
        else
        {
            joints.moveTo(0, start + speed * t);
        }
        arm->step(0.01_s);
        if (t > 0.5 && t < 1.9)
        {
            worst = std::max(
                worst, std::abs(start + speed * t - joints.position(0)));
        }
    }
    return worst;
}

// -----------------------------------------------------------------------------
TEST(Joints, TrackModeFollowsARampMuchBetterThanPositionMode)
{
    // Measured on this arm: 0.0047 rad against 0.035 rad (7.5 times).
    double const track = rampError(true);
    double const position = rampError(false);
    EXPECT_LT(track * 5.0, position)
        << "track " << track << " rad, position " << position << " rad";
}
