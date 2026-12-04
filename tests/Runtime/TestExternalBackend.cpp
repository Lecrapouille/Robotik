// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Another simulator owns the physics and the time: the cell takes what it
// sends.

#include "main.hpp"

#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Mission/StandaloneMission.hpp"
#include "RobotIK/Package/Scenario/Scenario.hpp"

// -----------------------------------------------------------------------------
/// An arm on the external backend, and a prop.
static robotik::CellDesc externalCell()
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = repoFile("data/packs/robotik.robots/robot_6axis.urdf");
    robotik::EntityDesc box;
    box.id = "box";
    box.type = robotik::EntityDesc::Type::Prop;
    box.shape = robotik::ShapeDesc{};
    box.pose.position = { 0.5, 0.0, 0.0 };
    robotik::CellDesc description;
    description.entities = { arm, box };
    description.physics.backend = robotik::PhysicsSpec::Backend::External;
    return description;
}

// -----------------------------------------------------------------------------
TEST(ExternalBackend, OnlyTheExternalBackendHasAnExternalWorld)
{
    robotik::CellDesc mujoco = externalCell();
    mujoco.physics.backend = robotik::PhysicsSpec::Backend::Mujoco;
    auto opened = robotik::StandaloneMission::open(std::move(mujoco));
    ASSERT_TRUE(opened) << opened.error();
    EXPECT_EQ(opened.value().cell().external(), nullptr);

    auto external = robotik::StandaloneMission::open(externalCell());
    ASSERT_TRUE(external) << external.error();
    EXPECT_NE(external.value().cell().external(), nullptr);
}

// -----------------------------------------------------------------------------
TEST(ExternalBackend, TheRobotIsWhereTheOtherSimulatorPutsIt)
{
    auto opened = robotik::StandaloneMission::open(externalCell());
    ASSERT_TRUE(opened) << opened.error();
    robotik::Mission& mission = opened.value().mission();
    robotik::RoboticCell& cell = mission.cell();
    robotik::ExternalWorld& world = *cell.external();

    world.setTime(robotik::Seconds(2.5));
    world.setBase("arm",
                  robotik::Pose{ { 1.0, 2.0, 0.0 },
                                 robotik::Quaternion::fromAngleAxis(
                                     robotik::Radians(0.5),
                                     robotik::Vector3(0.0, 0.0, 1.0)) });
    world.setJoint("arm", "joint2", 0.25);
    mission.step(robotik::Seconds(0.05));

    EXPECT_DOUBLE_EQ(cell.time().value(), 2.5)
        << "the clock is the time of the other simulator";
    robotik::Pose const base = cell.robot().getBase().pose;
    EXPECT_NEAR(base.position.x, 1.0, 1e-9);
    EXPECT_NEAR(base.position.y, 2.0, 1e-9);
    EXPECT_NEAR(robotik::yaw(base.rotation).value(), 0.5, 1e-9);
    robotik::JointSet const& joints = cell.robot().getJoints();
    EXPECT_NEAR(joints.getPosition(joints.require("joint2")), 0.25, 1e-9);
    EXPECT_NEAR(joints.getVelocity(joints.require("joint2")), 0.25 / 0.05, 1e-6)
        << "the speed of a joint is its change over the step";
    EXPECT_NEAR(joints.getPosition(joints.require("joint1")), 0.0, 1e-9)
        << "a joint never received keeps its position";
}

// -----------------------------------------------------------------------------
TEST(ExternalBackend, NothingIsSimulatedHere)
{
    auto opened = robotik::StandaloneMission::open(externalCell());
    ASSERT_TRUE(opened) << opened.error();
    robotik::ExternalWorld& world = *opened.value().cell().external();
    EXPECT_FALSE(world.raycast({}, { 1.0, 0.0, 0.0 }, robotik::Length(10.0)));
    EXPECT_FALSE(world.wrench("link1"));
    EXPECT_EQ(world.contacts(), 0);
    EXPECT_FALSE(world.weld("hold", true));
    EXPECT_FALSE(world.placeBody("box", robotik::Pose{}));
}

// -----------------------------------------------------------------------------
TEST(ExternalBackend, TheScenarioChoosesTheBackend)
{
    auto read = [](std::string const& p_physics)
    {
        robotik::ScenarioSource source;
        source.scenario = robotik::ConfigNode::parse(
                              "scenario:\n  id: s\n  physics: " + p_physics)
                              .take();
        source.world = robotik::ConfigNode::parse(R"(
world:
  id: w
  entities: [ { id: robot, type: robot, model: robotik.robots.robot_6axis } ]
)")
                           .take();
        source.package = ".";
        return robotik::readScenario(source, testAssets());
    };
    robotik::Result<robotik::Scenario> const external =
        read("{ backend: external }");
    ASSERT_TRUE(external) << external.error();
    EXPECT_EQ(external.value().cell.physics.backend,
              robotik::PhysicsSpec::Backend::External);
    robotik::Result<robotik::Scenario> const mujoco = read("{}");
    ASSERT_TRUE(mujoco) << mujoco.error();
    EXPECT_EQ(mujoco.value().cell.physics.backend,
              robotik::PhysicsSpec::Backend::Mujoco);
    robotik::Result<robotik::Scenario> const wrong = read("{ backend: gazebo }");
    ASSERT_FALSE(wrong);
    EXPECT_NE(wrong.error().find("mujoco or external, not 'gazebo'"),
              std::string::npos)
        << wrong.error();
}

// -----------------------------------------------------------------------------
TEST(ExternalBackend, PropsActorsAndRobotsStartWhereTheOtherSimulatorPutsThem)
{
    robotik::CellDesc description = externalCell();
    robotik::EntityDesc visitor;
    visitor.id = "visitor";
    visitor.type = robotik::EntityDesc::Type::Actor;
    visitor.pose.position = { 3.0, 0.0, 0.0 };
    description.entities.push_back(visitor);
    auto opened = robotik::StandaloneMission::open(std::move(description));
    ASSERT_TRUE(opened) << opened.error();
    robotik::Mission& mission = opened.value().mission();
    robotik::RoboticCell& cell = mission.cell();
    robotik::ExternalWorld& world = *cell.external();

    robotik::Quaternion const facing_y = robotik::Quaternion::fromAngleAxis(
        robotik::Radians(1.5707963), robotik::Vector3(0.0, 0.0, 1.0));
    world.setPose("box", robotik::Pose{ { -1.0, 4.0, 0.0 }, {} });
    world.setPose("visitor", robotik::Pose{ { 0.5, 5.0, 0.0 }, facing_y });
    world.setBase("arm", robotik::Pose{ { 7.0, 8.0, 0.0 }, {} });
    mission.reset(robotik::Seed{ 1U });

    EXPECT_NEAR(cell.requirePose("box").position.x, -1.0, 1e-6);
    EXPECT_NEAR(cell.requirePose("box").position.y, 4.0, 1e-6);
    robotik::Pose const visitor_pose = cell.requirePose("visitor");
    EXPECT_NEAR(visitor_pose.position.y, 5.0, 1e-6);
    EXPECT_NEAR(robotik::yaw(visitor_pose.rotation).value(), 1.5707963, 1e-5);
    EXPECT_NEAR(cell.robot().getBase().pose.position.x, 7.0, 1e-9);

    world.clear();
    mission.reset(robotik::Seed{ 1U });
    EXPECT_NEAR(cell.requirePose("visitor").position.x, 3.0, 1e-6)
        << "without a pose sent, the world file places the actor";
}
