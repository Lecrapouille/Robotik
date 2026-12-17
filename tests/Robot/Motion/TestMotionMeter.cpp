// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Motion/MotionMeter.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <algorithm>
#include <cmath>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The arm of the motion tests, with its physics.
static robotik::StandaloneRobot openArm()
{
    return robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis"));
}

// -----------------------------------------------------------------------------
TEST(MotionMeter, ConstantSpeedHasNoJerkAwayFromTheEnds)
{
    robotik::StandaloneRobot arm = openArm();
    robotik::JointSet& joints = arm.robot().getJoints();
    double const speed = 0.3;
    double const start = joints.getPosition(0);
    // A ramp of the base joint at constant speed, for 2 s.
    double worst = 0.0;
    double worst_error = 0.0;
    robotik::MotionMeter meter;
    for (int i = 1; i <= 200; ++i)
    {
        double const t = 0.01 * i;
        joints.follow(0, start + speed * t, speed);
        arm.step(0.01_s);
        meter.update(joints, robotik::Seconds(t));
        if (t > 0.5 && t < 1.9)
        {
            worst = std::max(worst, std::abs(meter.getJerk(0)));
            worst_error = std::max(worst_error, meter.getTrackingError(0));
        }
    }
    EXPECT_LT(worst, 0.5) << "jerk in the middle of the ramp";
    EXPECT_GT(meter.getMaxJerk(), worst) << "the start of the ramp jerks";
    EXPECT_LT(worst_error, 0.01);
    EXPECT_NEAR(std::abs(meter.getAcceleration(0)), 0.0, 0.1);
    meter.reset();
    EXPECT_EQ(meter.getMaxJerk(), 0.0);
}

// -----------------------------------------------------------------------------
TEST(MotionMeter, RuntimeMeasuresEachStepAndForgetsAtReset)
{
    robotik::StandaloneRobot arm = openArm();
    robotik::JointSet& joints = arm.robot().getJoints();
    joints.moveTo(0, joints.getPosition(0) + 0.5);
    for (int i = 0; i < 100; ++i)
    {
        arm.step(0.01_s);
    }
    robotik::MotionMeter const& meter = arm.runtime().getMotionMeter();
    EXPECT_GT(meter.getMaxAcceleration(), 0.1);
    EXPECT_GT(meter.getMaxJerk(), 1.0);
    // moveTo is a position step, not a tracked move.
    EXPECT_EQ(meter.getMaxTrackingError(), 0.0);
    arm.runtime().reset();
    EXPECT_EQ(meter.getMaxJerk(), 0.0);
}
