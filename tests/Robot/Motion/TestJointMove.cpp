// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "runtime/Robot/JointInternals.hpp"
#include "runtime/Robot/Motion/TimeLaw.hpp"

#include <cmath>
#include <numbers>
#include <random>
#include <vector>

using namespace robotik::literals;

//! Allowed excess over a limit: 0.1 %.
static constexpr double MARGIN = 1.001;

// -----------------------------------------------------------------------------
//! An arm of six turning joints in [-3, 3] rad. The first three have an
//! acceleration and a jerk limit; the last three have a speed only.
static robotik::JointSet sixJoints()
{
    robotik::JointSet joints;
    for (int i = 0; i < 6; ++i)
    {
        robotik::RevoluteLimits limits;
        limits.lower = -3.0_rad;
        limits.upper = 3.0_rad;
        limits.velocity = robotik::AngularVelocity(1.0 + 0.5 * i);
        if (i < 3)
        {
            limits.acceleration = robotik::AngularAcceleration(4.0 + i);
            limits.jerk = robotik::AngularJerk(40.0 + 10.0 * i);
        }
        (void)robotik::JointInternals::add(
            joints, "joint" + std::to_string(i), limits);
    }
    return joints;
}

// -----------------------------------------------------------------------------
//! A state at rest at @p_position.
static robotik::MotionState atRest(std::vector<double> p_position)
{
    robotik::MotionState state;
    state.velocity.assign(p_position.size(), 0.0);
    state.acceleration.assign(p_position.size(), 0.0);
    state.position = std::move(p_position);
    return state;
}

// -----------------------------------------------------------------------------
//! Checks the speed, the acceleration and the jerk of every row of a move.
static void expectUnderLimits(robotik::Motion const& p_motion,
                              robotik::MotionLimits const& p_limits)
{
    std::size_t const n = p_motion.joints;
    std::size_t const rows = robotik::countSamples(p_motion);
    double const step = p_motion.step.value();
    for (std::size_t k = 0; k < rows; ++k)
    {
        for (std::size_t i = 0; i < n; ++i)
        {
            ASSERT_LE(std::abs(p_motion.velocities[k * n + i]),
                      p_limits.velocity[i] * MARGIN);
            ASSERT_LE(std::abs(p_motion.accelerations[k * n + i]),
                      p_limits.acceleration[i] * MARGIN);
            // The last interval can be shorter than a step.
            if (k + 2U < rows)
            {
                double const jerk = (p_motion.accelerations[(k + 1) * n + i] -
                                     p_motion.accelerations[k * n + i]) /
                                    step;
                ASSERT_LE(std::abs(jerk), p_limits.jerk[i] * MARGIN);
            }
        }
    }
}

// -----------------------------------------------------------------------------
TEST(JointMove, LimitsOfJointsWithoutAccelerationAreEstimated)
{
    robotik::JointSet const joints = sixJoints();
    robotik::MotionLimits const limits = robotik::limitsOf(joints);
    // Joint 0 has its own limits.
    EXPECT_DOUBLE_EQ(limits.acceleration[0], 4.0);
    EXPECT_DOUBLE_EQ(limits.jerk[0], 40.0);
    // Joint 5 reaches 3.5 rad/s in 0.4 s, then its acceleration in 0.4 s.
    EXPECT_DOUBLE_EQ(limits.acceleration[5], 3.5 / 0.4);
    EXPECT_DOUBLE_EQ(limits.jerk[5], 3.5 / 0.4 / 0.4);
    EXPECT_EQ(limits.estimated, (std::vector<robotik::JointId>{ 3, 4, 5 }));
}

// -----------------------------------------------------------------------------
TEST(JointMove, ThousandRandomMovesStayUnderTheLimitsAndEndTogether)
{
    robotik::JointSet const joints = sixJoints();
    robotik::MotionLimits const limits = robotik::limitsOf(joints);
    std::mt19937 random(42);
    std::uniform_real_distribution<double> position(-2.9, 2.9);
    for (int run = 0; run < 1000; ++run)
    {
        std::vector<double> from(6);
        std::vector<double> goal(6);
        for (std::size_t i = 0; i < 6; ++i)
        {
            from[i] = position(random);
            goal[i] = position(random);
        }
        auto const motion =
            robotik::planJointMove(joints, atRest(from), goal, limits);
        ASSERT_TRUE(motion) << motion.error();
        expectUnderLimits(motion.value(), limits);

        // Every joint is at its goal, at rest, at the same last row; and
        // none was there one step before (they arrive together).
        robotik::MotionState end;
        robotik::sample(motion.value(), motion.value().duration, end);
        robotik::MotionState before;
        robotik::sample(
            motion.value(), motion.value().duration - 0.02_s, before);
        for (std::size_t i = 0; i < 6; ++i)
        {
            ASSERT_NEAR(end.position[i], goal[i], 1e-9);
            ASSERT_NEAR(end.velocity[i], 0.0, 1e-9);
            if (std::abs(goal[i] - from[i]) > 1e-3)
            {
                ASSERT_GT(std::abs(before.position[i] - goal[i]), 0.0);
            }
        }
    }
}

// -----------------------------------------------------------------------------
TEST(JointMove, HalfSpeedTakesTwiceTheTime)
{
    robotik::JointSet const joints = sixJoints();
    std::vector<double> const goal{ 2.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    auto const from = atRest(std::vector<double>(6, 0.0));
    auto const full =
        robotik::planJointMove(joints, from, goal, robotik::limitsOf(joints));
    auto const half = robotik::planJointMove(
        joints, from, goal, robotik::limitsOf(joints, 0.5));
    ASSERT_TRUE(full);
    ASSERT_TRUE(half);
    EXPECT_NEAR(
        (half.value().duration / full.value().duration).value(), 2.0, 0.01);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AGivenDurationMakesTheMoveSlower)
{
    robotik::JointSet const joints = sixJoints();
    std::vector<double> const goal{ 0.5, 0.0, 0.0, 0.0, 0.0, 0.0 };
    auto const motion =
        robotik::planJointMove(joints,
                               atRest(std::vector<double>(6, 0.0)),
                               goal,
                               robotik::limitsOf(joints),
                               4.0_s);
    ASSERT_TRUE(motion) << motion.error();
    EXPECT_NEAR(motion.value().duration.value(), 4.0, 1e-6);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AStartInMotionTurnsBackSmoothly)
{
    robotik::JointSet const joints = sixJoints();
    robotik::MotionLimits const limits = robotik::limitsOf(joints);
    robotik::MotionState from = atRest(std::vector<double>(6, 0.0));
    from.velocity[0] = 0.8; // moving away from the goal
    std::vector<double> const goal{ -1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    auto const motion = robotik::planJointMove(joints, from, goal, limits);
    ASSERT_TRUE(motion) << motion.error();
    EXPECT_NEAR(motion.value().velocities[0], 0.8, 1e-9);
    expectUnderLimits(motion.value(), limits);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AMoveToWhereTheJointsAreIsOneRowNotAnError)
{
    robotik::JointSet const joints = sixJoints();
    std::vector<double> const here(6, 0.1);
    auto const motion = robotik::planJointMove(
        joints, atRest(here), here, robotik::limitsOf(joints));
    ASSERT_TRUE(motion) << motion.error();
    EXPECT_GE(robotik::countSamples(motion.value()), 1U);
    robotik::MotionState end;
    robotik::sample(motion.value(), 1.0_s, end);
    EXPECT_NEAR(end.position[3], 0.1, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AGoalOutsideThePositionLimitsIsRefused)
{
    robotik::JointSet const joints = sixJoints();
    std::vector<double> const goal{ 3.5, 0.0, 0.0, 0.0, 0.0, 0.0 };
    auto const motion =
        robotik::planJointMove(joints,
                               atRest(std::vector<double>(6, 0.0)),
                               goal,
                               robotik::limitsOf(joints));
    ASSERT_FALSE(motion);
    EXPECT_NE(motion.error().find("joint_limit"), std::string::npos);
    EXPECT_NE(motion.error().find("joint0"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AWheelTakesTheShorterWayRound)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(1.0);
    (void)robotik::JointInternals::add(joints, "wheel", limits, true);
    // From 0.1 to 2 pi - 0.1: the shorter way is -0.2 rad.
    std::vector<double> const goal{ 2.0 * std::numbers::pi - 0.1 };
    auto const motion = robotik::planJointMove(
        joints, atRest({ 0.1 }), goal, robotik::limitsOf(joints));
    ASSERT_TRUE(motion) << motion.error();
    robotik::MotionState end;
    robotik::sample(motion.value(), motion.value().duration, end);
    EXPECT_NEAR(end.position[0], -0.1, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AWheelAskedForTheExactTurnGoesAllTheWay)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(1.0);
    (void)robotik::JointInternals::add(joints, "wheel", limits, true);
    // From 0.1 to 2 pi + 0.3: one turn and 0.2 rad more.
    std::vector<double> const goal{ 2.0 * std::numbers::pi + 0.3 };
    auto const motion = robotik::planJointMove(joints,
                                               atRest({ 0.1 }),
                                               goal,
                                               robotik::limitsOf(joints),
                                               std::nullopt,
                                               robotik::ContinuousTurn::Exact);
    ASSERT_TRUE(motion) << motion.error();
    robotik::MotionState end;
    robotik::sample(motion.value(), motion.value().duration, end);
    EXPECT_NEAR(end.position[0], goal[0], 1e-9);
}

// -----------------------------------------------------------------------------
TEST(JointMove, SamplingBetweenRowsIsSmooth)
{
    robotik::JointSet const joints = sixJoints();
    std::vector<double> const goal{ 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    auto const motion =
        robotik::planJointMove(joints,
                               atRest(std::vector<double>(6, 0.0)),
                               goal,
                               robotik::limitsOf(joints));
    ASSERT_TRUE(motion);
    // The position read every 1 ms never jumps more than the speed allows.
    robotik::MotionState state;
    double previous = 0.0;
    for (double t = 0.0; t <= motion.value().duration.value(); t += 0.001)
    {
        robotik::sample(motion.value(), robotik::Seconds(t), state);
        EXPECT_LE(std::abs(state.position[0] - previous), 1.0 * 0.001 * MARGIN);
        previous = state.position[0];
    }
}

// -----------------------------------------------------------------------------
TEST(JointMove, QuinticLawKeepsItsPeaksUnderTheLimits)
{
    std::vector<double> const goal{ 1.0, -0.5 };
    std::vector<double> const velocity{ 1.0, 1.0 };
    std::vector<double> const acceleration{ 2.0, 2.0 };
    std::vector<double> const jerk{ 10.0, 10.0 };
    robotik::MotionState const from = atRest({ 0.0, 0.0 });
    auto law = robotik::detail::makeQuinticLaw(2);
    auto const duration = law->plan(robotik::detail::TimeLawInput{
        from, goal, velocity, acceleration, jerk, std::nullopt });
    ASSERT_TRUE(duration);
    robotik::MotionState state = atRest({ 0.0, 0.0 });
    for (double t = 0.0; t <= duration.value().value(); t += 0.001)
    {
        law->at(robotik::Seconds(t), state);
        EXPECT_LE(std::abs(state.velocity[0]), velocity[0] * MARGIN);
        EXPECT_LE(std::abs(state.acceleration[0]), acceleration[0] * MARGIN);
    }
    law->at(duration.value(), state);
    EXPECT_NEAR(state.position[0], 1.0, 1e-12);
    EXPECT_NEAR(state.position[1], -0.5, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(JointMove, AMoveOfSomeJointsLeavesTheOthersAlone)
{
    robotik::JointSet joints = sixJoints();
    joints.moveTo(robotik::JointId(0), 0.7); // another skill holds joint 0
    std::vector<robotik::JointId> const ids{ 2, 4 };
    std::vector<double> const goal{ 0.3, -0.3 };
    auto motion = robotik::planJointMove(joints,
                                         ids,
                                         robotik::restingState(joints, ids),
                                         goal,
                                         robotik::limitsOf(joints));
    ASSERT_TRUE(motion) << motion.error();
    robotik::MotionPlayer player;
    player.start(motion.take());
    while (player.update(joints, 0.001_s))
    {
    }
    EXPECT_NEAR(joints.target(2), 0.3, 1e-9);
    EXPECT_NEAR(joints.target(4), -0.3, 1e-9);
    EXPECT_EQ(joints.mode(0), robotik::JointMode::Position);
    EXPECT_DOUBLE_EQ(joints.target(0), 0.7);
}

// -----------------------------------------------------------------------------
TEST(MotionPlayer, FollowsTheMoveThenStopsAtTheGoal)
{
    robotik::JointSet joints = sixJoints();
    std::vector<double> const goal{ 0.4, -0.2, 0.0, 0.0, 0.0, 0.1 };
    auto motion = robotik::planJointMove(
        joints, robotik::restingState(joints), goal, robotik::limitsOf(joints));
    ASSERT_TRUE(motion);
    robotik::MotionPlayer player;
    player.start(motion.take());
    int steps = 0;
    while (player.update(joints, 0.001_s))
    {
        ASSERT_EQ(joints.mode(0), robotik::JointMode::Track);
        ++steps;
    }
    EXPECT_GT(steps, 10);
    EXPECT_FALSE(player.isPlaying());
    for (robotik::JointId id = 0; id < 6; ++id)
    {
        EXPECT_NEAR(joints.target(id), goal[id], 1e-9);
    }
    EXPECT_NEAR(player.state().velocity[0], 0.0, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(Joints, TrackModeUsesTheReferenceAndItsSpeed)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(2.0);
    robotik::Revolute const joint =
        robotik::JointInternals::add(joints, "joint", limits);
    joints.gains(joint.id()).kp = 100.0;
    joints.gains(joint.id()).kd = 10.0;
    // No rate limit: the whole error and the reference speed count at once.
    joints.follow(joint.id(), 0.5, 0.3);
    robotik::JointInternals::control(joints, 0.001_s);
    EXPECT_NEAR(joints.effort(0), 100.0 * 0.5 + 10.0 * 0.3, 1e-9);
    EXPECT_TRUE(robotik::isPositionMode(joints.mode(0)));
    EXPECT_FALSE(robotik::Axis(joints, joint).hasReached(0.01_rad));
    joints.follow(joint.id(), 0.0, 0.0);
    EXPECT_TRUE(robotik::Axis(joints, joint).hasReached(0.01_rad));
}
