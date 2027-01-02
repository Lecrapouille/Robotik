// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include "runtime/Robot/RuntimeInternals.hpp"

#include <stdexcept>
#include <string>
#include <vector>

using namespace robotik::literals;
using robotik::MobileBase;
using robotik::WheelLayout;

namespace
{
//! Joints of mecanum.urdf, in the order of WheelLayout::mecanum.
std::vector<std::string> const MECANUM_JOINTS = { "front_left_joint",
                                                  "front_right_joint",
                                                  "rear_left_joint",
                                                  "rear_right_joint" };

// -----------------------------------------------------------------------------
//! The Mecanum base of the holonomic pack, without backend.
robotik::RobotRuntime mecanumRobot()
{
    return robotik::RobotRuntime(
        repoFile("data/packs/robotik.robots.generic.holonomic/mecanum.urdf"));
}

// -----------------------------------------------------------------------------
//! The table of the Mecanum base of the pack.
WheelLayout mecanumLayout()
{
    return robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
}

// -----------------------------------------------------------------------------
//! Targets of the wheel joints of @p p_base, as plain numbers.
std::vector<double> targetsOf(robotik::RobotRuntime const& p_runtime,
                              MobileBase const& p_base)
{
    std::vector<double> targets;
    for (robotik::JointId const id : p_base.joints())
    {
        EXPECT_EQ(p_runtime.robot().joints().mode(id),
                  robotik::JointMode::Velocity);
        targets.push_back(p_runtime.robot().joints().target(id));
    }
    return targets;
}
} // namespace

// -----------------------------------------------------------------------------
//! One velocity of the base spins the four wheels with the table.
TEST(MobileBase, DrivesEveryWheelFromOneVelocity)
{
    auto runtime = mecanumRobot();
    auto& base = runtime.addActuator<MobileBase>(
        "drive", mecanumLayout(), MECANUM_JOINTS);
    ASSERT_EQ(base.joints().size(), 4u);

    robotik::PlanarVelocity const made =
        base.drive({ 0.0_mps, 0.3_mps, 0.0_rad_per_s });
    EXPECT_THAT(targetsOf(runtime, base),
                ElementsAre(DoubleNear(-3.0, 1e-12),
                            DoubleNear(3.0, 1e-12),
                            DoubleNear(3.0, 1e-12),
                            DoubleNear(-3.0, 1e-12)));
    EXPECT_NEAR(made.lateral.value(), 0.3, 1e-12);
    EXPECT_NEAR(base.command().lateral.value(), 0.3, 1e-12);

    base.stop();
    EXPECT_THAT(targetsOf(runtime, base), Each(DoubleEq(0.0)));
    EXPECT_DOUBLE_EQ(base.command().lateral.value(), 0.0);
}

// -----------------------------------------------------------------------------
//! A differential drive is not asked in silence to slide: drive returns the
//! velocity that the two wheels really give.
TEST(MobileBase, ReturnsWhatADifferentialDriveCanMake)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_diff_drive_robot.urdf"));
    auto& base = runtime.addActuator<MobileBase>(
        "drive",
        robotik::require(WheelLayout::differential(0.1_m, 0.3_m)),
        std::vector<std::string>{ "left_wheel_joint", "right_wheel_joint" });

    robotik::PlanarVelocity const made =
        base.drive({ 0.2_mps, 0.3_mps, 0.5_rad_per_s });
    EXPECT_NEAR(made.forward.value(), 0.2, 1e-12);
    EXPECT_NEAR(made.lateral.value(), 0.0, 1e-12) << "no side slip";
    EXPECT_NEAR(made.yaw.value(), 0.5, 1e-12);
}

// -----------------------------------------------------------------------------
//! The limits keep the direction: the speed is cut as a whole, the wheels
//! are slowed together.
TEST(MobileBase, LimitsKeepTheDirectionOfMotion)
{
    auto runtime = mecanumRobot();
    MobileBase::Limits limits;
    limits.speed = 0.5_mps;
    limits.turn = 1.0_rad_per_s;
    auto& base = runtime.addActuator<MobileBase>(
        "drive", mecanumLayout(), MECANUM_JOINTS, limits);

    robotik::PlanarVelocity made =
        base.drive({ 0.6_mps, 0.8_mps, 3.0_rad_per_s });
    EXPECT_NEAR(made.forward.value(), 0.3, 1e-12);
    EXPECT_NEAR(made.lateral.value(), 0.4, 1e-12);
    EXPECT_NEAR(made.yaw.value(), 1.0, 1e-12);

    // A wheel limit of 2 rad/s: forward 1 m/s asks 10 rad/s per wheel.
    auto other = mecanumRobot();
    MobileBase::Limits wheel;
    wheel.wheel = 2.0_rad_per_s;
    auto& slow = other.addActuator<MobileBase>(
        "drive", mecanumLayout(), MECANUM_JOINTS, wheel);
    made = slow.drive({ 1.0_mps, 0.0_mps, 0.0_rad_per_s });
    EXPECT_NEAR(made.forward.value(), 0.2, 1e-12);
    EXPECT_THAT(targetsOf(other, slow), Each(DoubleNear(2.0, 1e-12)));
}

// -----------------------------------------------------------------------------
//! The measured wheel speeds give the velocity of the base (the odometry).
TEST(MobileBase, MeasuredWheelsGiveTheVelocityOfTheBase)
{
    auto runtime = mecanumRobot();
    auto& base = runtime.addActuator<MobileBase>(
        "drive", mecanumLayout(), MECANUM_JOINTS);
    auto& joints = runtime.robot().joints();
    // Forward at 1 m/s, the front left wheel blocked.
    double const measured[4] = { 0.0, 10.0, 10.0, 10.0 };
    for (std::size_t i = 0; i < 4; ++i)
    {
        robotik::Revolute const wheel =
            joints.requireRevolute(base.joints()[i]);
        robotik::RuntimeInternals::measureJoint(
            runtime,
            wheel,
            joints.position(wheel),
            robotik::AngularVelocity(measured[i]));
    }
    robotik::PlanarVelocity const v = base.velocity();
    EXPECT_NEAR(v.forward.value(), 0.75, 1e-12);
    EXPECT_NEAR(v.lateral.value(), 0.25, 1e-12);
    EXPECT_GT(v.yaw.value(), 0.0);
}

// -----------------------------------------------------------------------------
//! A failed base lets its wheels roll freely, as a failed motor.
TEST(MobileBase, AFailedBaseRollsFreely)
{
    auto runtime = mecanumRobot();
    auto& base = runtime.addActuator<MobileBase>(
        "drive", mecanumLayout(), MECANUM_JOINTS);
    (void)base.drive({ 0.5_mps, 0.0_mps, 0.0_rad_per_s });
    base.disable(runtime.robot());
    for (robotik::JointId const id : base.joints())
    {
        EXPECT_EQ(runtime.robot().joints().mode(id),
                  robotik::JointMode::Disabled);
    }
    EXPECT_DOUBLE_EQ(base.command().forward.value(), 0.0);
}

// -----------------------------------------------------------------------------
//! The base owns its wheels: a joint of another actuator, an unknown joint
//! or a wrong number of joints is refused when the actuator is added.
TEST(MobileBase, AWheelOfAnotherActuatorHasOneDriverAtATime)
{
    auto runtime = mecanumRobot();
    runtime.addActuator<robotik::Motor>("front_left", "front_left_joint");
    runtime.addActuator<MobileBase>("drive", mecanumLayout(), MECANUM_JOINTS);
    auto& resources = runtime.resources();
    auto const turned = resources.acquire({ resources.require("front_left") });
    ASSERT_TRUE(turned);
    EXPECT_FALSE(resources.acquire({ resources.require("drive") }));
}

// -----------------------------------------------------------------------------
TEST(MobileBase, RefusesAnUnknownJoint)
{
    auto other = mecanumRobot();
    EXPECT_THROW(other.addActuator<MobileBase>(
                     "drive",
                     mecanumLayout(),
                     std::vector<std::string>{ "front_left_joint",
                                               "front_right_joint",
                                               "rear_left_joint",
                                               "no_joint" }),
                 std::invalid_argument);
    EXPECT_THROW(other.addActuator<MobileBase>(
                     "drive",
                     mecanumLayout(),
                     std::vector<std::string>{ "front_left_joint" }),
                 std::invalid_argument);
    // The refused bases left the wheels free: a valid one is accepted.
    auto& base =
        other.addActuator<MobileBase>("drive", mecanumLayout(), MECANUM_JOINTS);
    EXPECT_EQ(base.joints().size(), 4u);
}
