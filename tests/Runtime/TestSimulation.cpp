// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "PickPlaceLogic.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <algorithm>

//! How a short run finished: verdict, time and the skill trace.
struct Outcome
{
    bool passed = true;
    double time = 0.0;
    std::vector<std::string> runs;
};

// -----------------------------------------------------------------------------
//! Resets, steps until the run ends, and returns how it finished.
static Outcome run(robotik::Simulation& p_simulation, robotik::Seed p_seed)
{
    p_simulation.reset(p_seed);
    while (!p_simulation.finished() &&
           p_simulation.time() < robotik::Seconds(60.0))
    {
        p_simulation.step(robotik::Seconds(0.01));
    }
    p_simulation.conclude();
    Outcome outcome;
    outcome.passed = p_simulation.passed();
    outcome.time = p_simulation.time().value();
    robotik::SkillScheduler const& skills = p_simulation.mission().skills();
    for (robotik::SkillRun const& entry : skills.trace())
    {
        outcome.runs.push_back(skills.name(entry.skill) + ":" +
                               robotik::toString(entry.state));
    }
    return outcome;
}

// -----------------------------------------------------------------------------
TEST(Scenario, LoadsWorldEntitiesFaultsAndAssertions)
{
    robotik::Scenario const scenario =
        robotik::loadScenario(repoFile("demos/PickAndPlace/scenarios/"
                                         "pick_and_place_faults.scenario.yaml"),
                                testAssets()).take();
    EXPECT_EQ(scenario.mission.id, "pick_and_place_faults");
    EXPECT_EQ(scenario.mission.seed, 7U);
    EXPECT_EQ(scenario.mission.controller.behavior_tree.filename(),
              "pick_and_place.bt.yaml");
    EXPECT_DOUBLE_EQ(scenario.timeout.value(), 60.0);

    robotik::CellDesc const& world = scenario.cell;
    EXPECT_EQ(world.id, "pick_place_cell");
    robotik::EntityDesc const& robot = robotik::onlyRobot(world);
    ASSERT_EQ(robot.sensors.size(), 1U);
    EXPECT_EQ(robot.sensors[0].name, "wrist_camera");
    EXPECT_EQ(robot.sensors[0].camera.parent, "link6");
    ASSERT_EQ(robot.actuators.size(), 1U);

    // The vacuum cup is a tool of its own, with its actuator; four other
    // tools wait in storage.
    robotik::EntityDesc const* tool = robotik::mountedTool(world);
    ASSERT_NE(tool, nullptr);
    EXPECT_EQ(tool->id, "vacuum");
    ASSERT_EQ(tool->actuators.size(), 1U);
    EXPECT_EQ(tool->actuators[0].type, robotik::ActuatorDesc::Type::Vacuum);
    EXPECT_EQ(std::ranges::count_if(
                  world.entities,
                  [](robotik::EntityDesc const& p_entity) noexcept
                  { return p_entity.type == robotik::EntityDesc::Type::Tool; }),
              5);

    robotik::EntityDesc const* cube = robotik::findEntity(world, "red_cube");
    ASSERT_NE(cube, nullptr);
    EXPECT_EQ(cube->type, robotik::EntityDesc::Type::Prop);
    EXPECT_DOUBLE_EQ(cube->randomize[0][1], 0.02);
    EXPECT_EQ(robotik::findEntity(world, "box")->shape->type,
              robotik::ShapeDesc::Type::Container);

    ASSERT_EQ(scenario.mission.faults.size(), 3U);
    EXPECT_FALSE(scenario.mission.faults[1].disable);
    ASSERT_EQ(scenario.assertions.size(), 5U);
    EXPECT_EQ(scenario.assertions[3].phase, robotik::AssertionPhase::Always);
}

// -----------------------------------------------------------------------------
TEST(Scenario, OverridesChangeTheWorldBeforeItIsRead)
{
    robotik::ScenarioSource source = robotik::loadScenarioSource(repoFile(
        "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml")).take();
    EXPECT_TRUE(robotik::overrideValue(
        source,
        "world.entities.red_cube.pose.position",
        robotik::ConfigNode::parse("[0.30, 0.10, 0.02]").take()));
    EXPECT_TRUE(robotik::overrideValue(
        source,
        "world.entities.robot.sensors.wrist_camera.noise",
        robotik::ConfigNode("0.05")));
    EXPECT_TRUE(robotik::overrideValue(
        source, "scenario.seed", robotik::ConfigNode("3")));
    robotik::Scenario const scenario =
        robotik::readScenario(source, testAssets()).take();
    EXPECT_EQ(scenario.mission.seed, 3U);
    EXPECT_DOUBLE_EQ(
        robotik::findEntity(scenario.cell, "red_cube")->pose.position.x, 0.30);
    EXPECT_DOUBLE_EQ(
        robotik::onlyRobot(scenario.cell).sensors[0].camera.noise, 0.05);
    EXPECT_FALSE(robotik::overrideValue(
        source, "world.entities.nobody.mass", robotik::ConfigNode("1")));
    EXPECT_FALSE(
        robotik::overrideValue(source, "seed", robotik::ConfigNode("1")));
}

// -----------------------------------------------------------------------------
TEST(Scenario, WorldErrorsNameTheEntity)
{
    robotik::ScenarioSource source = robotik::loadScenarioSource(repoFile(
        "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml")).take();
    EXPECT_TRUE(robotik::overrideValue(
        source, "world.entities.box.type", robotik::ConfigNode("robot")));
    robotik::Result<robotik::Scenario> const read =
        robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read) << "a second robot must be refused";
    EXPECT_NE(read.error().find("pick_place_cell.world.yaml"),
              std::string::npos)
        << read.error();
}

// -----------------------------------------------------------------------------
TEST(Simulation, AnotherToolBringsItsOwnActuators)
{
    robotik::Scenario scenario = robotik::loadScenario(
        repoFile("demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"),
        testAssets()).take();
    ASSERT_TRUE(robotik::mountTool(scenario.cell, "fingers"));
    // The assertions name the vacuum gripper, which is gone with its tool:
    // they no longer compile, and this test is about the actuators.
    scenario.assertions.clear();
    PickPlaceLogic logic;
    compages::world::World world;
    robotik::Simulation simulation(world, std::move(scenario), nullptr, &logic);
    EXPECT_EQ(simulation.cell().robot().getActuators().find("gripper"),
              nullptr);
    EXPECT_EQ(query(simulation, "(tool_is_attached fingers robot.flange)"),
              1.0);
    EXPECT_EQ(query(simulation, "(tool_is_attached vacuum robot.flange)"),
              0.0);
    EXPECT_THROW((void)simulation.cell().requirePose("vacuum"),
                 std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(Simulation, PickAndPlaceSucceedsAndReplays)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::loadScenario(
            repoFile(
                "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"),
            testAssets())
            .take(),
        &logic));
    robotik::Simulation& simulation = opened.simulation();

    Outcome const first = run(simulation, robotik::Seed{ 11 });
    EXPECT_TRUE(first.passed);
    Outcome const other = run(simulation, robotik::Seed{ 12 });
    EXPECT_TRUE(other.passed);
    Outcome const again = run(simulation, robotik::Seed{ 11 });
    EXPECT_EQ(first.runs, again.runs);
    EXPECT_DOUBLE_EQ(first.time, again.time);
}

// -----------------------------------------------------------------------------
TEST(Simulation, DetectWaitsUntilCameraIsRestored)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::loadScenario(repoFile("demos/PickAndPlace/scenarios/"
                                       "pick_and_place_faults.scenario.yaml"),
                              testAssets())
            .take(),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 7 });
    robotik::SkillId const detect =
        simulation.mission().skills().find("Detect(red_cube)");
    ASSERT_NE(detect, robotik::NO_SKILL);
    while (simulation.time() < robotik::Seconds(0.99))
    {
        simulation.step(robotik::Seconds(0.01));
        EXPECT_NE(simulation.mission().skills().state(detect),
                  robotik::SkillState::Succeeded);
    }
    while (simulation.time() < robotik::Seconds(1.05))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_EQ(simulation.mission().skills().state(detect),
              robotik::SkillState::Succeeded);
}

// -----------------------------------------------------------------------------
TEST(Simulation, SurvivesACameraFailure)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::loadScenario(repoFile("demos/PickAndPlace/scenarios/"
                                       "pick_and_place_faults.scenario.yaml"),
                              testAssets())
            .take(),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    Outcome const outcome = run(simulation, robotik::Seed{ 7 });
    EXPECT_TRUE(outcome.passed);
    EXPECT_FALSE(
        simulation.cell().getResources().isAvailable("wrist_camera"));
}

// -----------------------------------------------------------------------------
TEST(Simulation, FailedAssertionDoesNotStopTheRun)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::loadScenario(
            repoFile(
                "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"),
            testAssets())
            .take(),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 11 });
    simulation.step(robotik::Seconds(0.01));
    bool failed = false;
    for (robotik::Check const& check : simulation.checks())
    {
        failed = failed || !ok(check);
    }
    EXPECT_TRUE(failed);
    EXPECT_FALSE(simulation.finished());
    simulation.step(robotik::Seconds(0.01));
    EXPECT_FALSE(simulation.finished());
}

// -----------------------------------------------------------------------------
TEST(Simulation, EmergencyStopPreemptsTheArm)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::loadScenario(
            repoFile(
                "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"),
            testAssets())
            .take(),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    robotik::SkillScheduler& skills = simulation.mission().skills();
    robotik::SkillId const stop = skills.find("Stop");
    ASSERT_NE(stop, robotik::NO_SKILL);

    for (int i = 0; i < 100; ++i)
    {
        simulation.step(robotik::Seconds(0.01));
    }
    robotik::SkillId const approach = skills.find("Approach(red_cube)");
    ASSERT_EQ(skills.state(approach), robotik::SkillState::Running);

    robotik::RunId const emergency = skills.request(stop);
    simulation.step(robotik::Seconds(0.01));
    EXPECT_EQ(skills.state(stop), robotik::SkillState::Running);
    // Preempted, not failed: the approach waits for the arm again.
    EXPECT_EQ(skills.state(approach), robotik::SkillState::Waiting);
    EXPECT_EQ(skills.reason(approach), robotik::SkillReason::Preempted);
    EXPECT_EQ(skills.trace()[skills.trace().size() - 2U].reason,
              robotik::SkillReason::Preempted);

    // The emergency ends: the approach starts again.
    skills.cancel(emergency);
    simulation.step(robotik::Seconds(0.01));
    simulation.step(robotik::Seconds(0.01));
    EXPECT_EQ(skills.state(approach), robotik::SkillState::Running);
}
