// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Compages/World/World.hpp"

#include <cmath>
#include <limits>
#include <numbers>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! A robot with one revolute joint (revolute_joint, child arm_link).
static std::filesystem::path urdf()
{
    return repoFile("tests/data/robots/simple_revolute_robot.urdf");
}

// ----------------------------------------------------------------------------
TEST(RobotScene, TheRobotRunsWithoutAScene)
{
    robotik::RobotRuntime runtime(urdf());
    runtime.step(0.01_s);

    // The runtime reads the limits from the URDF itself, as the loader of
    // Compages did: position and speed from <limit>, no effort limit.
    robotik::JointSet const& joints = runtime.robot().joints();
    robotik::RevoluteLimits const limits =
        joints.limits(joints.requireRevolute("revolute_joint"));
    EXPECT_DOUBLE_EQ(limits.lower.value(), -3.14159);
    EXPECT_DOUBLE_EQ(limits.upper.value(), 3.14159);
    EXPECT_DOUBLE_EQ(limits.velocity.value(), 1.0);
    EXPECT_TRUE(std::isinf(limits.effort.value()));
    EXPECT_EQ(runtime.robot().model().links,
              std::vector<std::string>{ "arm_link" });
}

// ----------------------------------------------------------------------------
TEST(RobotScene, LinksFollowTheJointsAndTheTrueBase)
{
    robotik::RobotRuntime runtime(urdf());
    compages::world::World world;
    robotik::RobotScene scene(world, runtime);

    // A scene does not start its robot: nothing moves before activate.
    EXPECT_EQ(scene.step(0.01_s),
              robotik::RobotRuntime::StepStatus::NOT_ACTIVE);
    EXPECT_EQ(runtime.stage(), robotik::RobotRuntime::Stage::CONFIGURED);
    robotik::require(runtime.activate());

    robotik::JointSet& joints = runtime.robot().joints();
    runtime.placeJoint(joints.requireRevolute("revolute_joint"), 0.4_rad);
    runtime.setStartPose(robotik::Pose{ robotik::Vector3(1.0, 2.0, 0.0), {} });
    scene.step(0.01_s);

    auto const* joint = scene.jointLink(robotik::JointId{ 0 })
                            .find<compages::world::RevoluteJoint>();
    ASSERT_NE(joint, nullptr);
    EXPECT_NEAR(joint->state.position.value.value(), 0.4, 1e-6);
    // The root is drawn at the true base, turned into the Y-up of Compages.
    compages::Vector3f const at = scene.root().position();
    compages::Vector3f const expected =
        scene.urdfFrame() * compages::Vector3f(1.0F, 2.0F, 0.0F);
    EXPECT_NEAR(at.x, expected.x, 1e-5);
    EXPECT_NEAR(at.y, expected.y, 1e-5);
    EXPECT_NEAR(at.z, expected.z, 1e-5);
}

// ----------------------------------------------------------------------------
TEST(RobotScene, LeavesTheRuntimeWhenItIsDestroyed)
{
    robotik::RobotRuntime runtime(urdf());
    robotik::require(runtime.activate());
    {
        compages::world::World world;
        robotik::RobotScene scene(world, runtime);
        scene.step(0.01_s);
    }
    EXPECT_EQ(runtime.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
}

// ----------------------------------------------------------------------------
TEST(RobotScene, ReadingsGoOnTheEntityOfTheSensorLink)
{
    robotik::RobotRuntime runtime(urdf());
    robotik::ImuDesc imu;
    imu.parent = "arm_link";
    imu.frequency = robotik::Frequency(0.0); // every step
    (void)runtime.addSensor<robotik::Imu>("imu", imu);
    robotik::require(runtime.activate());
    compages::world::World world;
    robotik::RobotScene scene(world, runtime);

    compages::world::Entity const link = scene.link("arm_link");
    ASSERT_TRUE(link);
    EXPECT_EQ(link.find<robotik::ImuReading>(), nullptr);
    scene.step(0.01_s);
    scene.step(0.01_s);
    auto const* reading = link.find<robotik::ImuReading>();
    ASSERT_NE(reading, nullptr);
    EXPECT_EQ(reading->sequence,
              runtime.robot()
                  .requireSensor<robotik::Imu>("imu")
                  .reading()
                  .sequence);
}

// ----------------------------------------------------------------------------
TEST(RobotScene, ARangeScannerSeesABoxOfTheScene)
{
    // The base looks along +Y (turned a quarter about Z); one beam, ahead.
    robotik::RobotRuntime runtime(urdf());
    runtime.setStartPose(
        robotik::Pose{ robotik::Vector3::ZERO,
                       robotik::Quaternion::fromAngleAxis(
                           robotik::Radians(std::numbers::pi / 2.0),
                           robotik::Vector3(0.0, 0.0, 1.0)) });
    robotik::RangeScannerDesc range;
    range.beams = 1;
    range.max_range = 5.0_m;
    range.frequency = robotik::Frequency(0.0);
    robotik::RangeScanner const& scanner =
        runtime.addSensor<robotik::RangeScanner>("range", range);

    // Without a scene there is nothing to hit.
    robotik::require(runtime.activate());
    runtime.step(0.01_s);
    ASSERT_TRUE(scanner.reading().valid);
    EXPECT_FLOAT_EQ(scanner.reading().ranges.at(0).value(), 5.0F);

    // A box 2 m ahead, placed as a cell places its props: under a Z-up frame.
    compages::world::World world;
    {
        robotik::RobotScene scene(world, runtime);
        compages::world::Entity frame =
            world.entity("frame").rotation(scene.urdfFrame());
        robotik::ecs::Shape box;
        box.size = { 0.2_m, 0.2_m, 0.2_m };
        world.entity("box").parent(frame).position(0.0F, 2.0F, 0.0F).set(box);
        scene.step(0.01_s);
        EXPECT_NEAR(scanner.reading().ranges.at(0).value(), 1.9F, 1e-4F);
    }
    // The scanner must not retain a query into the destroyed scene.
    runtime.step(0.01_s);
    EXPECT_FLOAT_EQ(scanner.reading().ranges.at(0).value(), 5.0F);
}
