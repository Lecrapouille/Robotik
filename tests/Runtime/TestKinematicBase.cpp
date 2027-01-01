// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace robotik::literals;
using robotik::AngularVelocity;
using robotik::JointId;
using robotik::KinematicBase;
using robotik::PlanarVelocity;
using robotik::WheelLayout;

namespace
{
//! Joints of mecanum.urdf, in the order of WheelLayout::mecanum.
std::vector<std::string> const MECANUM_JOINTS = { "front_left_joint",
                                                  "front_right_joint",
                                                  "rear_left_joint",
                                                  "rear_right_joint" };

//! Period of the tests.
constexpr robotik::Seconds DT{ 0.01 };

// -----------------------------------------------------------------------------
//! The table of the Mecanum base of the pack.
WheelLayout mecanumLayout()
{
    return robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
}

// ****************************************************************************
//! The Mecanum base of the pack moved by a KinematicBase. The joints have no
//! actuator, so a test commands each wheel alone.
// ****************************************************************************
struct Base
{
    robotik::RobotRuntime runtime{ repoFile(
        "data/packs/robotik.robots.generic.holonomic/mecanum.urdf") };
    KinematicBase* backend = nullptr;
    std::array<JointId, 4> ids{};

    // -----------------------------------------------------------------------------
    explicit Base(robotik::Seconds p_time_constant)
    {
        auto owned = std::make_unique<KinematicBase>(
            mecanumLayout(), MECANUM_JOINTS, p_time_constant);
        backend = owned.get();
        runtime.connect(std::move(owned));
        for (std::size_t i = 0; i < ids.size(); ++i)
        {
            ids[i] = runtime.robot()
                         .joints()
                         .requireRevolute(MECANUM_JOINTS[i])
                         .id();
        }
    }

    // -----------------------------------------------------------------------------
    //! Spins every wheel at the speed of @p p_velocity.
    void drive(PlanarVelocity const& p_velocity)
    {
        std::array<AngularVelocity, 4> speeds{};
        mecanumLayout().toWheelSpeeds(p_velocity, speeds);
        for (std::size_t i = 0; i < ids.size(); ++i)
        {
            runtime.robot().joints().spin(ids[i], speeds[i].value());
        }
    }

    // -----------------------------------------------------------------------------
    //! Runs @p p_steps periods.
    void run(int p_steps)
    {
        for (int i = 0; i < p_steps; ++i)
        {
            runtime.step(DT);
        }
    }

    // -----------------------------------------------------------------------------
    //! Measured speed of wheel @p p_wheel.
    double speedOf(std::size_t p_wheel) const
    {
        return runtime.robot().joints().velocity(ids[p_wheel]);
    }
};

//! Sideways at 0.3 m/s: the wheels turn at -3, 3, 3, -3 rad/s.
PlanarVelocity const SIDEWAYS{ 0.0_mps, 0.3_mps, 0.0_rad_per_s };
} // namespace

// -----------------------------------------------------------------------------
//! Without delay, the base moves as the table says and the wheels measure
//! their commands.
TEST(KinematicBase, IdealBaseFollowsTheTable)
{
    Base base(0.0_s);
    base.runtime.setStartPose(
        robotik::Pose{ robotik::Vector3(1.0, 2.0, 0.0), {} });
    robotik::require(base.runtime.activate());
    base.drive(SIDEWAYS);
    base.run(100);

    robotik::BaseState const& truth = base.runtime.trueBase();
    EXPECT_NEAR(truth.pose.position.x, 1.0, 1e-9);
    EXPECT_NEAR(truth.pose.position.y, 2.3, 1e-9);
    EXPECT_NEAR(robotik::yaw(truth.pose.rotation).value(), 0.0, 1e-9);
    EXPECT_NEAR(truth.twist.linear.y.value(), 0.3, 1e-9);
    EXPECT_NEAR(base.speedOf(0), -3.0, 1e-9);
    EXPECT_NEAR(base.speedOf(1), 3.0, 1e-9);
    EXPECT_NEAR(base.backend->state().pose.position.y, 2.3, 1e-9);
}

// -----------------------------------------------------------------------------
//! With a time constant, a wheel reaches 63 % of its command after one time
//! constant.
TEST(KinematicBase, WheelsFollowTheirCommandsWithADelay)
{
    Base base(0.05_s);
    robotik::require(base.runtime.activate());
    base.drive(SIDEWAYS);
    base.run(1);
    EXPECT_NEAR(base.speedOf(1), 3.0 * (1.0 - std::exp(-0.2)), 1e-9);
    base.run(4);
    EXPECT_NEAR(base.speedOf(1), 3.0 * (1.0 - std::exp(-1.0)), 1e-9);
    base.run(95);
    EXPECT_NEAR(base.speedOf(1), 3.0, 1e-6);
    // The base went less far than an ideal one, by about one time constant:
    // step k moves 0.3 (1 - q^k) dt with q = exp(-0.2).
    double const q = std::exp(-0.2);
    EXPECT_NEAR(base.runtime.trueBase().pose.position.y,
                0.3 - 0.3 * DT.value() * q / (1.0 - q),
                1e-6);
}

// -----------------------------------------------------------------------------
//! A wheel without torque turns as the other wheels push the base: it does
//! not brake it.
TEST(KinematicBase, FreeWheelRollsWithTheBase)
{
    Base base(0.0_s);
    robotik::require(base.runtime.activate());
    base.drive(SIDEWAYS);
    base.runtime.robot().joints().release(base.ids[0]);
    base.run(100);

    EXPECT_NEAR(base.runtime.trueBase().pose.position.y, 0.3, 1e-3);
    EXPECT_NEAR(base.speedOf(0), -3.0, 1e-2);
}

// -----------------------------------------------------------------------------
//! A held wheel brakes: the base moves less and turns.
TEST(KinematicBase, HeldWheelBrakesTheBase)
{
    Base base(0.0_s);
    robotik::require(base.runtime.activate());
    base.drive(SIDEWAYS);
    base.runtime.robot().joints().hold(base.ids[0]);
    base.run(10);

    EXPECT_NEAR(base.speedOf(0), 0.0, 1e-12);
    EXPECT_NEAR(
        base.runtime.trueBase().twist.linear.y.value(), 0.75 * 0.3, 1e-2);
    EXPECT_GT(std::abs(base.runtime.trueBase().twist.angular.z.value()),
              0.1);
}

// -----------------------------------------------------------------------------
//! The real wheels may change between runs, never their number.
TEST(KinematicBase, LayoutChangesKeepTheNumberOfWheels)
{
    Base base(0.0_s);
    auto const bigger =
        robotik::require(WheelLayout::mecanum(0.11_m, 0.22_m, 0.25_m));
    base.backend->setLayout(bigger);
    EXPECT_DOUBLE_EQ(base.backend->layout().wheel(0).radius.value(),
                     0.11);

    auto const kiwi = robotik::require(WheelLayout::kiwi(0.05_m, 0.2_m));
    EXPECT_THROW(base.backend->setLayout(kiwi), std::invalid_argument);
    EXPECT_THROW(KinematicBase(kiwi, MECANUM_JOINTS, 0.0_s),
                 std::invalid_argument);
}
