// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

// -----------------------------------------------------------------------------
//! Reads a world from YAML text, with the packs of the repository.
static robotik::Result<robotik::CellDesc>
world(char const* p_yaml,
      std::filesystem::path const& p_directory = ".",
      robotik::AssetResolver const& p_assets = testAssets())
{
    return robotik::readWorld(
        robotik::ConfigNode::parse(p_yaml).take(), p_directory, p_assets);
}

// -----------------------------------------------------------------------------
TEST(RobotFile, EntityTakesTheRobotOfAPackAndOverridesItsFields)
{
    auto const cell = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis_camera
    pose: { position: [1.0, 0.0, 0.0] }
    home: { joint2: 0.5 }
    sensors: { wrist_camera: { noise: 0.0 } }
)");
    ASSERT_TRUE(cell) << cell.error();
    robotik::EntityDesc const& robot = cell.value().entities.at(0);
    EXPECT_EQ(robot.type, robotik::EntityDesc::Type::Robot);
    EXPECT_EQ(robot.model_ref, "robotik.robots.generic.arm6.robot_6axis");
    EXPECT_DOUBLE_EQ(robot.pose.position.x, 1.0);
    // joint2 from the world, the other joints from the robot file.
    EXPECT_DOUBLE_EQ(robot.home.angles.at("joint2").value(), 0.5);
    EXPECT_DOUBLE_EQ(robot.home.angles.at("joint3").value(), 1.3);
    ASSERT_EQ(robot.sensors.size(), 1U);
    EXPECT_EQ(robot.sensors[0].name, "wrist_camera");
    EXPECT_DOUBLE_EQ(robot.sensors[0].camera.noise, 0.0);
    EXPECT_DOUBLE_EQ(robot.sensors[0].camera.frequency.value(), 15.0);
    ASSERT_EQ(robot.actuators.size(), 1U);
    EXPECT_EQ(robot.actuators[0].name, "arm");
}

// -----------------------------------------------------------------------------
TEST(RobotFile, NullRemovesAFieldOfTheRobotFile)
{
    auto const cell = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis_camera
    sensors: { wrist_camera: ~ }
    actuators: { joints: { type: joint_group } }
)");
    ASSERT_TRUE(cell) << cell.error();
    robotik::EntityDesc const& robot = cell.value().entities.at(0);
    EXPECT_TRUE(robot.sensors.empty());
    // A new device is added next to those of the robot file.
    ASSERT_EQ(robot.actuators.size(), 2U);
    EXPECT_EQ(robot.actuators[1].name, "joints");
}

// -----------------------------------------------------------------------------
TEST(RobotFile, PathIsReadInThePackageAndDevicesBelongToTheirRobot)
{
    // arm.robot.yaml uses robotik.robots.generic.arm6.arm_6axis and changes joint1. The
    // two robots both have the actuator "arm": a device belongs to its robot.
    auto const cell = world(R"(
id: cell
entities:
  - { id: left, use: arm.robot.yaml }
  - { id: right, use: arm.robot.yaml, pose: { position: [0.0, 1.0, 0.0] } }
)",
                            repoFile("tests/Assets/fixtures/package"));
    ASSERT_TRUE(cell) << cell.error();
    robotik::EntityDesc const& left = cell.value().entities.at(0);
    EXPECT_DOUBLE_EQ(left.home.angles.at("joint1").value(), 0.1);
    EXPECT_DOUBLE_EQ(left.home.angles.at("joint3").value(), 1.3);
    ASSERT_EQ(left.actuators.size(), 1U);
    EXPECT_EQ(left.actuators[0].name, "arm");
    ASSERT_EQ(cell.value().entities.at(1).actuators.size(), 1U);
    EXPECT_EQ(cell.value().entities.at(1).actuators[0].name, "arm");

    auto const outside = world(R"(
id: cell
entities:
  - { id: robot, use: ../roots1/robotik.robots/bad.robot.yaml }
)",
                               repoFile("tests/Assets/fixtures/package"));
    ASSERT_FALSE(outside);
    EXPECT_NE(outside.error().find("leaves the package"), std::string::npos)
        << outside.error();
}

// -----------------------------------------------------------------------------
TEST(RobotFile, MistakesAreLoadErrors)
{
    auto const unknown = world(R"(
id: cell
entities:
  - { id: robot, use: robotik.robots.generic.arm6.no_such_robot }
)");
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.error().find("no robot 'no_such_robot'"),
              std::string::npos)
        << unknown.error();

    auto const model = world(R"(
id: cell
entities:
  - { id: robot, use: robotik.robots.generic.arm6.arm_6axis, model: robotik.robots.generic.arm6.robot_6axis }
)");
    ASSERT_FALSE(model);
    EXPECT_NE(model.error().find("entity 'robot'"), std::string::npos)
        << model.error();

    auto const type = world(R"(
id: cell
entities:
  - { id: robot, type: tool, use: robotik.robots.generic.arm6.arm_6axis }
)");
    EXPECT_FALSE(type);

    auto const joint = world(R"(
id: cell
entities:
  - { id: robot, use: robotik.robots.generic.arm6.arm_6axis, home: { joint9: 0.0 } }
)");
    ASSERT_FALSE(joint);
    EXPECT_NE(joint.error().find("joint9"), std::string::npos) << joint.error();

    robotik::AssetResolver assets;
    assets.addRoot(repoFile("tests/Assets/fixtures/roots1"));
    auto const file_model = world(R"(
id: cell
entities:
  - { id: robot, use: robotik.robots.bad }
)",
                                  ".",
                                  assets);
    ASSERT_FALSE(file_model);
    EXPECT_NE(file_model.error().find("by id"), std::string::npos)
        << file_model.error();

    auto const loop = world(R"(
id: cell
entities:
  - { id: robot, use: loop.robot.yaml }
)",
                            repoFile("tests/Assets/fixtures/package"));
    ASSERT_FALSE(loop);
    EXPECT_NE(loop.error().find("comes back to itself"), std::string::npos)
        << loop.error();
}

// -----------------------------------------------------------------------------
//! A mobile base is read with its wheels: the table of the pack and a joint
//! whose axis points the other way.
TEST(RobotFile, MobileBaseReadsItsWheels)
{
    auto const cell = world(R"(
id: cell
entities:
  - id: base
    use: robotik.robots.generic.holonomic.mecanum_base
  - id: cart
    use: robotik.robots.generic.holonomic.kiwi_base
    pose: { position: [2.0, 0.0, 0.1] }
    actuators:
      drive:
        type: mobile_base
        kinematics: differential
        radius: 0.1
        track: 0.4
        axle: -0.1
        joints: [front_joint, rear_left_joint]
        reversed: [rear_left_joint]
        max_speed: 0.5
)");
    ASSERT_TRUE(cell) << cell.error();
    robotik::ActuatorDesc const& mecanum =
        cell.value().entities.at(0).actuators.at(0);
    EXPECT_EQ(mecanum.type, robotik::ActuatorDesc::Type::MobileBase);
    ASSERT_TRUE(mecanum.wheels);
    EXPECT_EQ(mecanum.wheels->countWheels(), 4u);
    EXPECT_TRUE(mecanum.wheels->isHolonomic());

    robotik::ActuatorDesc const& cart =
        cell.value().entities.at(1).actuators.at(0);
    ASSERT_TRUE(cart.wheels);
    EXPECT_FALSE(cart.wheels->isHolonomic());
    EXPECT_DOUBLE_EQ(cart.wheels->getWheel(0).forward, 1.0);
    EXPECT_DOUBLE_EQ(cart.wheels->getWheel(1).forward, -1.0);
    EXPECT_DOUBLE_EQ(cart.wheels->getWheel(1).x.value(), -0.1);
    EXPECT_DOUBLE_EQ(cart.limits.speed.value(), 0.5);
}

// -----------------------------------------------------------------------------
//! A mobile base that cannot be built is a load error that says why. (A new
//! name: the entries of "drive" would merge with the one of the pack.)
TEST(RobotFile, MobileBaseErrorsSayWhatIsWrong)
{
    auto const error = [](char const* p_drive)
    {
        std::string const yaml = std::string(R"(
id: cell
entities:
  - id: base
    use: robotik.robots.generic.holonomic.kiwi_base
    actuators:
      other: )") + p_drive + "\n";
        auto const cell = world(yaml.c_str());
        return cell ? std::string() : cell.error();
    };
    EXPECT_THAT(error("{ type: mobile_base, kinematics: tank, radius: 0.1 }"),
                HasSubstr("differential, mecanum or kiwi"));
    EXPECT_THAT(error("{ type: mobile_base, kinematics: kiwi, radius: 0.1, "
                      "joints: [front_joint] }"),
                HasSubstr("kiwi needs 'distance'"));
    EXPECT_THAT(error("{ type: mobile_base, kinematics: kiwi, radius: 0.1, "
                      "distance: 0.3, joints: [front_joint] }"),
                HasSubstr("needs 3 joints"));
    EXPECT_THAT(error("{ type: mobile_base, kinematics: kiwi, radius: -1, "
                      "distance: 0.3, joints: [a, b, c] }"),
                HasSubstr("'radius' must be above zero"));
    EXPECT_THAT(error("{ type: mobile_base, kinematics: kiwi, radius: 0.1, "
                      "distance: 0.3, joints: [a, b, c], reversed: [d] }"),
                HasSubstr("reversed joint 'd' is not in joints"));
    EXPECT_THAT(error("{ type: mobile_base, kinematics: kiwi, radius: 0.1, "
                      "distance: 0.3, joints: [a, b, c], speed: 1 }"),
                HasSubstr("speed"));
}
