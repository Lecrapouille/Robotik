// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Context.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <cmath>

//! Two copies of the same arm, each with its vacuum cup, face to face.
static char const* const TWO_ARMS = R"(
id: two_arms
entities:
  - id: left
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
    pose: { position: [0.0, -0.6, 0.0] }
    actuators:
      arm: { type: joint_group }
  - id: left_cup
    type: tool
    model: robotik.tools.vacuum
    attach: { parent: left.flange, frame: tool_mount }
    actuators:
      gripper: { type: vacuum }
  - id: right
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
    pose: { position: [0.0, 0.6, 0.0] }
    actuators:
      arm: { type: joint_group }
  - id: right_cup
    type: tool
    model: robotik.tools.vacuum
    attach: { parent: right.flange, frame: tool_mount }
    actuators:
      gripper: { type: vacuum }
)";

// -----------------------------------------------------------------------------
//! A scenario around the world of @ref TWO_ARMS.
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
    EXPECT_EQ(robotik::robotsOf(world).front()->id, "left");
    ASSERT_NE(robotik::mountedTool(world, "right"), nullptr);
    EXPECT_EQ(robotik::mountedTool(world, "right")->id, "right_cup");
    // Several robots: no implicit one, a robot is named.
    EXPECT_THROW((void)robotik::onlyRobot(world), std::logic_error);
    EXPECT_THROW((void)robotik::mountedTool(world), std::logic_error);

    // Both robots have an "arm" and a "gripper": a device belongs to its
    // robot (resource right.gripper). On one robot, a name is used once,
    // the devices of its tool included.
    robotik::ConfigNode bad = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(bad.set("entities.right_cup.actuators",
                        robotik::ConfigNode::parse("arm: { type: vacuum }").take()));
    auto const twice = robotik::readWorld(bad, ".", testAssets());
    ASSERT_FALSE(twice);
    EXPECT_NE(twice.error().find("on the robot 'right'"), std::string::npos)
        << twice.error();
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
    robotik::RobotRuntime* left = simulation.cell().findRuntime("left");
    robotik::RobotRuntime* right = simulation.cell().findRuntime("right");
    ASSERT_NE(left, nullptr);
    ASSERT_NE(right, nullptr);
    EXPECT_EQ(&simulation.cell().requireRuntime("left"), left);
    EXPECT_EQ(&simulation.cell().requireRobot("right"), &right->robot());
    EXPECT_EQ(simulation.cell().findRobot("nobody"), nullptr);
    EXPECT_THROW((void)simulation.cell().requireRobot("nobody"),
                 std::invalid_argument);
    EXPECT_EQ(&simulation.mission().requireContext("right").robot,
              &right->robot());
    EXPECT_EQ(simulation.mission().requireContext("right").team.size(), 2U);
    // Several robots: robot(), runtime() and requireContext() name none.
    EXPECT_THROW((void)simulation.cell().robot(), std::logic_error);
    EXPECT_THROW((void)simulation.cell().runtime(), std::logic_error);
    EXPECT_THROW((void)simulation.mission().requireContext(),
                 std::logic_error);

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
    // The shared physics advanced once per step, not once per robot.
    EXPECT_NEAR(left->getTime().value(), 2.0, 1e-9);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(collision_count left)").value(), 0.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(joint_limits_respected right)").value(), 1.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(holding right.gripper)").value(), 0.0);
}

//! A skill of the cell: it drives no robot and counts its ticks.
class CountCellSkill final: public robotik::CellSkill
{
public:

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::CellContext& p_context,
                         robotik::Seconds) override
    {
        robots = p_context.team.size();
        last = p_context.time;
        return ++ticks < 3 ? robotik::Status::RUNNING
                           : robotik::Status::SUCCESS;
    }

    int ticks = 0;
    std::size_t robots = 0U;
    robotik::Seconds last{};
};

//! A skill of one robot that does nothing.
class IdleSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        return robotik::Status::RUNNING;
    }
};

// -----------------------------------------------------------------------------
TEST(Simulation, EveryRobotHasItsEmergencyStop)
{
    // The red button of the simulator requests each emergency skill: with two
    // robots, no skill is named "Stop".
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(twoArms()));
    robotik::Simulation& simulation = opened.simulation();
    robotik::SkillScheduler& skills = simulation.mission().skills();
    EXPECT_EQ(skills.find("Stop"), robotik::NO_SKILL);
    std::vector<robotik::SkillId> stops;
    for (robotik::SkillId id = 0; id < skills.size(); ++id)
    {
        if (skills.description(id).emergency)
        {
            stops.push_back(id);
        }
    }
    ASSERT_EQ(stops.size(), 2U);
    EXPECT_NE(skills.description(stops[0]).robot,
              skills.description(stops[1]).robot);

    // A skill that never ends holds the first robot.
    robotik::SkillId const work = skills.add(
        robotik::SkillSpec{ .name = "Work",
                            .resources = skills.description(stops[0]).resources,
                            .robot = skills.description(stops[0]).robot },
        std::make_unique<IdleSkill>());
    skills.request(work);
    simulation.step(robotik::Seconds(0.01));
    ASSERT_EQ(skills.state(work), robotik::SkillState::Running);
    for (robotik::SkillId const stop : stops)
    {
        skills.request(stop);
    }
    simulation.step(robotik::Seconds(0.01));
    EXPECT_EQ(skills.state(stops[0]), robotik::SkillState::Running);
    EXPECT_EQ(skills.state(stops[1]), robotik::SkillState::Running);
    EXPECT_NE(skills.state(work), robotik::SkillState::Running);
}

// -----------------------------------------------------------------------------
TEST(Simulation, CellContextNamesNoRobot)
{
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(twoArms()));
    robotik::Simulation& simulation = opened.simulation();
    robotik::SimulatedMission& mission = simulation.mission();

    // The context of the cell: every robot, read only, none chosen.
    robotik::CellContext const& cell = mission.getCellContext();
    ASSERT_EQ(cell.team.size(), 2U);
    EXPECT_EQ(cell.id, simulation.cell().getDesc().id);
    EXPECT_EQ(&robotik::requireTeammate(cell, "left"),
              &simulation.cell().requireRobot("left"));
    EXPECT_THROW((void)robotik::requireTeammate(cell, "nobody"),
                 std::logic_error);
    EXPECT_THROW((void)robotik::onlyRobot(cell), std::logic_error);

    // A skill of the cell gets the cell context, with the time of the tick.
    auto counter = std::make_unique<CountCellSkill>();
    CountCellSkill const& count = *counter;
    robotik::SkillId const id = mission.skills().add(
        robotik::SkillSpec{ .name = "Count" }, std::move(counter));
    mission.skills().request(id);
    for (int i = 0; i < 5; ++i)
    {
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_EQ(mission.skills().state(id), robotik::SkillState::Succeeded);
    EXPECT_EQ(count.ticks, 3);
    EXPECT_EQ(count.robots, 2U);
    EXPECT_GT(count.last.value(), 0.0);

    // A skill of the cell names no robot and reads no precondition.
    EXPECT_THROW(mission.skills().add<CountCellSkill>(
                     robotik::SkillSpec{ .name = "A", .robot = "left" }),
                 std::logic_error);
    robotik::SkillSpec guarded{ .name = "B" };
    guarded.preconditions.push_back(
        { "never", [](robotik::RobotContext const&) noexcept { return false; } });
    EXPECT_THROW(mission.skills().add<CountCellSkill>(std::move(guarded)),
                 std::logic_error);

    // A skill of a robot that names none: there is no first robot.
    robotik::SkillId const lost =
        mission.skills().add<IdleSkill>(robotik::SkillSpec{ .name = "Lost" });
    mission.skills().request(lost);
    EXPECT_THROW(simulation.step(robotik::Seconds(0.01)), std::logic_error);
}

//! Devices fixed to the cell, next to the two arms of @ref TWO_ARMS.
static char const* const CELL_DEVICES = R"(
cell:
  sensors:
    top_camera: { type: camera, position: [0.0, 0.0, 1.5], fov: 60 }
    hall_mic: { type: microphone }
  actuators:
    announcer: { type: speaker }
)";

// -----------------------------------------------------------------------------
//! Reads @ref TWO_ARMS with @p p_extra added at the root of the world.
static robotik::Result<robotik::CellDesc> twoArmsWith(std::string const& p_extra)
{
    return robotik::readWorld(
        robotik::ConfigNode::parse(std::string(TWO_ARMS) + p_extra).take(),
        ".",
        testAssets());
}

// -----------------------------------------------------------------------------
TEST(World, DevicesOfTheCell)
{
    robotik::CellDesc const world = twoArmsWith(CELL_DEVICES).take();
    ASSERT_EQ(world.sensors.size(), 2U);
    ASSERT_EQ(world.actuators.size(), 1U);
    EXPECT_EQ(world.sensors.front().name, "top_camera");

    // Nothing on the cell moves: no IMU, no joint, no parent link.
    auto const imu = twoArmsWith("cell: { sensors: { imu: { type: imu } } }");
    ASSERT_FALSE(imu);
    EXPECT_NE(imu.error().find("does not move"), std::string::npos)
        << imu.error();
    auto const parented = twoArmsWith(
        "cell: { sensors: { cam: { type: camera, parent: link6 } } }");
    ASSERT_FALSE(parented);
    EXPECT_NE(parented.error().find("no parent link"), std::string::npos)
        << parented.error();
    auto const motor = twoArmsWith(
        "cell: { actuators: { belt: { type: motor, joint: j } } }");
    ASSERT_FALSE(motor);
    EXPECT_NE(motor.error().find("a speaker only"), std::string::npos)
        << motor.error();

    // "cell" names the devices of the cell: no entity takes it.
    robotik::ConfigNode named = robotik::ConfigNode::parse(TWO_ARMS).take();
    EXPECT_TRUE(named.set("entities.right_cup.id",
                          robotik::ConfigNode::parse("cell").take()));
    auto const taken = robotik::readWorld(named, ".", testAssets());
    ASSERT_FALSE(taken);
    EXPECT_NE(taken.error().find("'cell'"), std::string::npos) << taken.error();
}

// -----------------------------------------------------------------------------
TEST(Simulation, DevicesOfTheCellAreNotARobot)
{
    robotik::Scenario scenario = twoArms();
    scenario.cell = twoArmsWith(CELL_DEVICES).take();
    // Not a test of the camera: it draws no picture.
    scenario.mission.perception.fidelity = robotik::PerceptionFidelity::Truth;
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    robotik::RoboticCell& cell = simulation.cell();

    // A robot without joints, named cell, outside the robots.
    robotik::Robot const& devices = cell.getDevices().robot();
    EXPECT_EQ(devices.getId(), "cell");
    EXPECT_EQ(devices.getJoints().countJoints(), 0U);
    EXPECT_EQ(cell.robots().size(), 2U);
    EXPECT_EQ(cell.findRobot("cell"), nullptr);
    robotik::Camera const& top =
        devices.requireSensor<robotik::Camera>("top_camera");
    EXPECT_NE(devices.findActuator<robotik::Speaker>("announcer"), nullptr);

    // Its resources: cell.<device>, faults included.
    robotik::ResourceManager const& resources =
        std::as_const(cell).getResources();
    robotik::ResourceId const id = resources.find("cell.top_camera");
    ASSERT_NE(id, robotik::NO_RESOURCE);
    EXPECT_EQ(devices.getSensors().getResource(top), id);
    EXPECT_EQ(resources.find("top_camera"), id);

    // The skills of the cell read them.
    EXPECT_EQ(simulation.mission().getCellContext().devices, &devices);
    EXPECT_EQ(simulation.mission().requireContext("left").devices, &devices);

    // The camera is placed in the world frame and counts the time.
    for (int i = 0; i < 10; ++i)
    {
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_NEAR(cell.getDevices().getTime().value(),
                cell.requireRuntime("left").getTime().value(),
                1e-9);
}
