// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Mobility/WheelOdometry.hpp"

#include <cmath>
#include <numbers>

using namespace robotik::literals;
using robotik::Pose;
using robotik::WheelOdometry;

// -----------------------------------------------------------------------------
//! A quarter of a circle of radius 1 m ends where the geometry says, and the
//! velocity is given in world axes.
TEST(WheelOdometry, FollowsAnArcFromTheStartPose)
{
    WheelOdometry odometry;
    odometry.reset(Pose{ robotik::Vector3(1.0, 2.0, 0.1), {} });
    constexpr double PI = std::numbers::pi;
    // 1 m/s forward, 1 rad/s: a circle of radius 1 m, a quarter in pi/2 s.
    robotik::PlanarVelocity const arc{ 1.0_mps, 0.0_mps, 1.0_rad_per_s };
    for (int i = 0; i < 100; ++i)
    {
        odometry.update(arc, robotik::Seconds(PI / 200.0));
    }
    Pose const& pose = odometry.getPose();
    EXPECT_NEAR(pose.position.x, 2.0, 1e-9);
    EXPECT_NEAR(pose.position.y, 3.0, 1e-9);
    EXPECT_NEAR(pose.position.z, 0.1, 1e-12);
    EXPECT_NEAR(robotik::yaw(pose.rotation).value(), PI / 2.0, 1e-9);

    // Facing +Y at the end: forward is +Y in the world (at the middle of
    // the last period, a little before pi/2).
    robotik::BaseState const& state = odometry.getState();
    EXPECT_NEAR(state.twist.linear.x.value(), std::sin(PI / 400.0), 1e-9);
    EXPECT_NEAR(state.twist.linear.y.value(), std::cos(PI / 400.0), 1e-9);
    EXPECT_NEAR(state.twist.angular.z.value(), 1.0, 1e-12);
    EXPECT_NEAR(odometry.getVelocity().forward.value(), 1.0, 1e-12);
}

// -----------------------------------------------------------------------------
//! A fix replaces the pose and keeps the velocity; a reset stops the base.
TEST(WheelOdometry, FixReplacesThePoseAndResetStops)
{
    WheelOdometry odometry;
    odometry.reset(Pose{});
    odometry.update({ 0.0_mps, 0.5_mps, 0.0_rad_per_s }, 1.0_s);
    EXPECT_NEAR(odometry.getPose().position.y, 0.5, 1e-12);

    odometry.correct(Pose{ robotik::Vector3(0.0, 0.45, 0.0), {} });
    EXPECT_NEAR(odometry.getPose().position.y, 0.45, 1e-12);
    EXPECT_NEAR(odometry.getState().twist.linear.y.value(), 0.5, 1e-12);

    odometry.reset(Pose{ robotik::Vector3(3.0, 0.0, 0.0), {} });
    EXPECT_NEAR(odometry.getPose().position.x, 3.0, 1e-12);
    EXPECT_DOUBLE_EQ(odometry.getState().twist.linear.y.value(), 0.0);
    EXPECT_DOUBLE_EQ(odometry.getVelocity().lateral.value(), 0.0);
}
