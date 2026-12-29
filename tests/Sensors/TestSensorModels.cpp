// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"
#include "DarkView.hpp"

#include "PickPlaceScenario.hpp"

#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include "Compages/World/World.hpp"

// -----------------------------------------------------------------------------
TEST(NoiseModel, IdealChannelDrawsNothing)
{
    robotik::Random used(robotik::Seed{ 3 });
    robotik::Random untouched(robotik::Seed{ 3 });
    robotik::NoiseModel const ideal;
    EXPECT_TRUE(robotik::isIdeal(ideal));
    EXPECT_DOUBLE_EQ(applyNoise(ideal, 1.25, used), 1.25);
    // The stream was not consumed: both generators still agree.
    EXPECT_DOUBLE_EQ(used.uniform(), untouched.uniform());
}

// -----------------------------------------------------------------------------
TEST(NoiseModel, BiasResolutionAndSaturation)
{
    robotik::Random random(robotik::Seed{ 1 });
    robotik::NoiseModel model;
    model.bias = 0.3;
    model.resolution = 0.25;
    model.min = -1.0;
    model.max = 1.0;
    EXPECT_DOUBLE_EQ(applyNoise(model, 0.1, random),
                     0.5); // 0.4 rounded to 0.25 steps
    EXPECT_DOUBLE_EQ(applyNoise(model, 5.0, random), 1.0);
    EXPECT_DOUBLE_EQ(applyNoise(model, -5.0, random), -1.0);

    robotik::NoiseModel const noisy = robotik::gaussianNoise(0.1);
    double sum = 0.0;
    for (int i = 0; i < 2000; ++i)
    {
        sum += applyNoise(noisy, 2.0, random);
    }
    EXPECT_NEAR(sum / 2000.0, 2.0, 0.02);
}

// -----------------------------------------------------------------------------
TEST(LatencyBuffer, DeliversAfterTheLatencyWithTheCaptureStamp)
{
    robotik::LatencyBuffer<robotik::ImuReading> buffer;
    buffer.setLatency(robotik::Seconds(0.05));
    robotik::ImuReading reading;
    reading.stamp = robotik::Seconds(0.01);
    reading.valid = true;
    buffer.push(reading.stamp, reading);
    EXPECT_FALSE(buffer.advance(robotik::Seconds(0.05)));
    EXPECT_FALSE(buffer.getCurrent().valid);
    EXPECT_TRUE(buffer.advance(robotik::Seconds(0.06)));
    EXPECT_TRUE(buffer.getCurrent().valid);
    EXPECT_DOUBLE_EQ(buffer.getCurrent().stamp.value(), 0.01);
}

// -----------------------------------------------------------------------------
TEST(Imu, ReadingHasAHeaderALatencyAndGoesInvalidOnFailure)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::ImuDesc config;
    config.parent = "base_link";
    config.frequency = robotik::Frequency(100.0);
    config.latency = robotik::Seconds(0.03);
    robotik::Imu& imu = robot.addSensor<robotik::Imu>("imu", config);

    robot.activate();
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    EXPECT_FALSE(imu.getReading().valid)
        << "nothing delivered within the latency";
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    ASSERT_TRUE(imu.getReading().valid);
    EXPECT_EQ(imu.getReading().frame, "imu");
    EXPECT_EQ(imu.getReading().sequence, 1U);
    EXPECT_DOUBLE_EQ(imu.getReading().stamp.value(), 0.01);
    // At rest the accelerometer reads the reaction to gravity, upward.
    EXPECT_NEAR(imu.getReading().acceleration.z.value(), 9.80665, 1e-6);

    robot.getResources().fail("imu");
    robot.step(robotik::Seconds(0.01));
    EXPECT_FALSE(imu.getReading().valid);
}

// -----------------------------------------------------------------------------
TEST(World, EverySensorTypeIsDeclaredInYaml)
{
    robotik::ConfigNode const world = robotik::ConfigNode::parse(R"(
id: lab
entities:
  - id: robot
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
    sensors:
      eye: { type: rgbd, parent: link6, fov: 60, resolution: [64, 48] }
      imu:
        type: imu
        parent: base_link
        frequency: 200
        latency: 0.002
        accelerometer: { sigma: 0.02, bias: 0.05, saturation: [-160, 160] }
        gyroscope: 0.001
      lidar: { type: range, parent: base_link, beams: 90, fov: 180, max_range: 5,
               noise: { sigma: 0.01, resolution: 0.001 } }
      wrist: { type: force_torque, link: link6, force: 0.5, torque: 0.02 }
)")
                                          .take();
    robotik::CellDesc const description =
        robotik::readWorld(world, ".", testAssets()).take();
    std::vector<robotik::SensorDesc> const& sensors =
        robotik::onlyRobot(description).sensors;
    ASSERT_EQ(sensors.size(), 4U);
    EXPECT_EQ(sensors[0].type, robotik::SensorDesc::Type::Camera);
    EXPECT_TRUE(sensors[0].camera.depth);
    EXPECT_EQ(sensors[1].type, robotik::SensorDesc::Type::Imu);
    EXPECT_DOUBLE_EQ(sensors[1].imu.latency.value(), 0.002);
    EXPECT_DOUBLE_EQ(sensors[1].imu.accelerometer.bias.value(), 0.05);
    EXPECT_DOUBLE_EQ(sensors[1].imu.accelerometer.max.value(), 160.0);
    EXPECT_DOUBLE_EQ(sensors[1].imu.gyroscope.sigma.value(), 0.001);
    EXPECT_EQ(sensors[2].type, robotik::SensorDesc::Type::Range);
    EXPECT_EQ(sensors[2].range.beams, 90U);
    EXPECT_DOUBLE_EQ(sensors[2].range.noise.resolution.value(), 0.001);
    EXPECT_EQ(sensors[3].type, robotik::SensorDesc::Type::ForceTorque);
    EXPECT_EQ(sensors[3].force_torque.link, "link6");

    robotik::ConfigNode bad = world;
    EXPECT_TRUE(
        bad.set("entities.robot.sensors.wrist.link", robotik::ConfigNode("")));
    EXPECT_FALSE(robotik::readWorld(bad, ".", testAssets()));
    bad = world;
    EXPECT_TRUE(bad.set("entities.robot.sensors.eye.latency",
                        robotik::ConfigNode("0.1")));
    EXPECT_FALSE(robotik::readWorld(bad, ".", testAssets()));
    bad = world;
    EXPECT_TRUE(bad.set("entities.robot.sensors.eye.type",
                        robotik::ConfigNode("sonar")));
    EXPECT_FALSE(robotik::readWorld(bad, ".", testAssets()));
}

// -----------------------------------------------------------------------------
TEST(Simulation, GroundTruthIsNotGivenUnlessTheScenarioAsks)
{
    auto build = [](char const* p_policy)
    {
        robotik::ScenarioSource source =
            robotik::loadScenarioSource(
                repoFile("demos/PickAndPlace/scenarios/"
                         "pick_and_place.scenario.yaml"))
                .take();
        EXPECT_TRUE(robotik::overrideValue(source,
                                           "scenario.perception.fidelity",
                                           robotik::ConfigNode(p_policy)));
        return robotik::readScenario(source, testAssets()).take();
    };
    {
        PickPlaceScenario logic;
        compages::world::World world;
        DarkView dark;
        robotik::Simulation blind(world, build("sensed"), &logic);
        dark.attach(blind.cell().getFeed());
        EXPECT_FALSE(robotik::hasPerceptionMock(blind.mission()));
        // A camera without pictures: the robot never sees the cube.
        for (int i = 0; i < 300 && !blind.finished(); ++i)
        {
            blind.step(robotik::Seconds(0.01));
        }
        blind.conclude();
        EXPECT_FALSE(blind.passed());
        EXPECT_FALSE(observed(*blind.mission().getBeliefs().find("red_cube")));
    }
    {
        PickPlaceScenario logic;
        compages::world::World world;
        robotik::Simulation mocked(world, build("truth"), &logic);
        EXPECT_TRUE(robotik::hasPerceptionMock(mocked.mission()));
    }
}
