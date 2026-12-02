// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/RobotContext.hpp"

#include "RobotIK/Package/StandaloneSimulation.hpp"

#include "RobotIK/Package/Simulation.hpp"
#include "RobotIK/Common/Config.hpp"

#include "Compages/World/World.hpp"

#include <cmath>

/// Two copies of the same arm, each with its vacuum cup, face to face.
static char const* const TWO_ARMS = R"(
id: two_arms
entities:
  - id: left
    type: robot
    model: robotik.robots.robot_6axis
    pose: { position: [0.0, -0.6, 0.0] }
    actuators:
      left_arm: { type: joint_group }
  - id: left_cup
    type: tool
    model: robotik.tools.vacuum
    attach: { parent: left.flange, frame: tool_mount }
    actuators:
      left_gripper: { type: vacuum }
  - id: right
    type: robot
    model: robotik.robots.robot_6axis
    pose: { position: [0.0, 0.6, 0.0] }
    actuators:
      right_arm: { type: joint_group }
  - id: right_cup
    type: tool
    model: robotik.tools.vacuum
    attach: { parent: right.flange, frame: tool_mount }
    actuators:
      right_gripper: { type: vacuum }
)";

// -----------------------------------------------------------------------------
/// A scenario around the world of @ref TWO_ARMS.
static robotik::Scenario twoArms()
{
    robotik::Scenario scenario;
    scenario.mission.id = "two_arms";
    scenario.cell = robotik::readWorld(
        robotik::ConfigNode::parse(TWO_ARMS).take(), ".", testAssets()).take();
    return scenario;
}

// -----------------------------------------------------------------------------
TEST(World, SeveralRobotsEachWithItsTool)
{
    robotik::CellDesc const world = twoArms().cell;
    ASSERT_EQ(robotik::robotsOf(world).size(), 2U);
    EXPECT_EQ(robotik::firstRobot(world).id, "left");
    ASSERT_NE(robotik::mountedTool(world, "right"), nullptr);
    EXPECT_EQ(robotik::mountedTool(world, "right")->id, "right_cup");
    EXPECT_EQ(robotik::mountedTool(world)->id, "left_cup");

    // Robots share one resource manager: a device name is used once.
    robotik::ConfigNode bad = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(bad.set(
        "entities.right_cup.actuators",
        robotik::ConfigNode::parse("left_gripper: { type: vacuum }").take()));
    EXPECT_FALSE(robotik::readWorld(bad, ".", testAssets()));
}

// -----------------------------------------------------------------------------
TEST(World, ToolTouchesItsWorkpiece)
{
    // The right cup works on the left arm: their contacts are not collisions.
    robotik::ConfigNode node = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(node.set("entities.right_cup.touches",
             robotik::ConfigNode::parse("[left]").take()));
    robotik::CellDesc const world =
        robotik::readWorld(node, ".", testAssets()).take();
    ASSERT_NE(robotik::findEntity(world, "right_cup"), nullptr);
    EXPECT_EQ(robotik::findEntity(world, "right_cup")->touches,
              std::vector<std::string>{ "left" });

    // Only a tool touches, and only another entity of the world.
    robotik::ConfigNode robot = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(robot.set("entities.right.touches",
                          robotik::ConfigNode::parse("[left]").take()));
    EXPECT_FALSE(robotik::readWorld(robot, ".", testAssets()));
    robotik::ConfigNode unknown = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(unknown.set("entities.right_cup.touches",
                robotik::ConfigNode::parse("[tray]").take()));
    EXPECT_FALSE(robotik::readWorld(unknown, ".", testAssets()));
}

// -----------------------------------------------------------------------------
TEST(Simulation, TwoCopiesOfAModelBodyShareThePhysics)
{
    // Give two copies of the same fixed model different MuJoCo name prefixes,
    // using their world ids. Their body names must not conflict.
    robotik::ConfigNode const node =
        robotik::ConfigNode::parse(std::string(TWO_ARMS) + R"(
  - { id: stand_a, type: body, model: robotik.tools.vacuum, physics: fixed,
      pose: { position: [0.5, -0.2, 0.0] } }
  - { id: stand_b, type: body, model: robotik.tools.vacuum, physics: fixed,
      pose: { position: [0.5, 0.2, 0.0] } }
)").take();
    robotik::Scenario scenario;
    scenario.mission.id = "two_bodies";
    scenario.cell = robotik::readWorld(node, ".", testAssets()).take();
    compages::world::World world;
    robotik::Simulation simulation(world, scenario);
    simulation.step(robotik::Seconds(0.01));
    EXPECT_NEAR(
        simulation.cell().requirePose("stand_a").position.y, -0.2, 1e-6);
    EXPECT_NEAR(simulation.cell().requirePose("stand_b").position.y, 0.2, 1e-6);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(touching stand_a stand_b)").value(),
        0.0);
}

// -----------------------------------------------------------------------------
TEST(Simulation, TwoRobotsShareOnePhysics)
{
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(twoArms()));
    robotik::Simulation& simulation = opened.simulation();
    ASSERT_EQ(simulation.cell().robots().size(), 2U);
    robotik::RobotRuntime* left = simulation.cell().runtime("left");
    robotik::RobotRuntime* right = simulation.cell().runtime("right");
    ASSERT_NE(left, nullptr);
    ASSERT_NE(right, nullptr);
    EXPECT_EQ(&simulation.cell().runtime(), left);
    EXPECT_EQ(&simulation.mission().requireContext("right").robot,
              &right->robot());
    EXPECT_EQ(simulation.mission().requireContext("right").team.size(), 2U);
    EXPECT_EQ(&simulation.mission().requireContext().robot, &left->robot());

    // A skill of the right arm reads the left one, and moves a belief of
    // the world frame into its own base frame.
    robotik::RobotContext const& context =
        simulation.mission().requireContext("right");
    EXPECT_EQ(robotik::findTeammate(context, "left"), &left->robot());
    EXPECT_EQ(robotik::findTeammate(context, "right"), &right->robot());
    EXPECT_EQ(robotik::findTeammate(context, "nobody"), nullptr);
    robotik::Vector3 const belief(0.4, 0.1, 0.2);
    robotik::Vector3 const in_base = robotik::toBase(context, belief);
    robotik::Vector3 const back = right->robot().getBase().pose * in_base;
    EXPECT_NEAR(robotik::distance(back, belief).value(), 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(
        robotik::norm(robotik::beliefFrame(simulation.mission()).position), 0.0);

    // Each robot keeps its own joint names and its own skills.
    EXPECT_NE(left->robot().getJoints().find("joint1"), robotik::NO_JOINT);
    EXPECT_NE(right->robot().getJoints().find("joint1"), robotik::NO_JOINT);
    EXPECT_NE(simulation.mission().skills().find("left.Home"), robotik::NO_SKILL);
    EXPECT_NE(simulation.mission().skills().find("right.Stop"), robotik::NO_SKILL);
    EXPECT_EQ(simulation.mission().skills().find("Home"), robotik::NO_SKILL);

    // Bases where the world file puts them.
    EXPECT_NEAR(simulation.cell().requirePose("left").position.y, -0.6, 1e-9);
    EXPECT_NEAR(simulation.cell().requirePose("right").position.y, 0.6, 1e-9);

    // Moving the right arm leaves the left one where it is.
    robotik::JointId const joint = right->robot().getJoints().find("joint1");
    double const left_before = left->robot().getJoints().getPosition(joint);
    right->robot().getJoints().moveTo(joint, 0.5);
    for (int i = 0; i < 200; ++i)
    {
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_NEAR(right->robot().getJoints().getPosition(joint), 0.5, 0.02);
    EXPECT_NEAR(
        left->robot().getJoints().getPosition(joint), left_before, 1e-3);
    EXPECT_NEAR(left->getTime().value(),
                right->getTime().value(),
                1e-12);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(collision_count left)").value(), 0.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(joint_limits_respected right)").value(), 1.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(holding right_gripper)").value(), 0.0);
}
