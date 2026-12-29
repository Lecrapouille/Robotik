// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"
#include "DarkView.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "PickPlaceScenario.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <string>

// -----------------------------------------------------------------------------
//! The pick-and-place scenario with some values changed before it is read.
static robotik::Scenario
pickAndPlace(char const* p_file,
             std::vector<std::pair<char const*, char const*>> const& p_changes)
{
    robotik::ScenarioSource source = robotik::loadScenarioSource(repoFile(p_file)).take();
    for (auto const& [path, value] : p_changes)
    {
        EXPECT_TRUE(robotik::overrideValue(source, path, robotik::ConfigNode(value)));
    }
    return robotik::readScenario(source, testAssets()).take();
}

// -----------------------------------------------------------------------------
//! Steps until the run ends or @p_limit seconds.
static void runFor(robotik::Simulation& p_simulation, double p_limit)
{
    while (!p_simulation.finished() && p_simulation.time() < robotik::Seconds(p_limit))
    {
        p_simulation.step(robotik::Seconds(0.01));
    }
    p_simulation.conclude();
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, EachObjectSaysWhereItsBeliefComesFrom)
{
    // The box is sensed: its camera needs a source, here one without
    // pictures (no GPU).
    PickPlaceScenario logic;
    DarkView dark;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        pickAndPlace(
            "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml",
            { { "scenario.perception.fidelity", "truth" },
              { "scenario.perception.overrides.box", "sensed" } }),
        &logic));
    dark.attach(opened.getFeed());
    robotik::Simulation& simulation = opened.simulation();
    EXPECT_EQ(robotik::perceptionOf(simulation.mission(), "red_cube"), robotik::PerceptionFidelity::Truth);
    EXPECT_EQ(robotik::perceptionOf(simulation.mission(), "box"), robotik::PerceptionFidelity::Sensed);
    simulation.step(robotik::Seconds(0.01));
    robotik::WorldObject const* cube = simulation.mission().getBeliefs().find("red_cube");
    ASSERT_NE(cube, nullptr);
    EXPECT_EQ(cube->source, robotik::BeliefSource::Truth);
    EXPECT_EQ(simulation.mission().getBeliefs().find("box")->source, robotik::BeliefSource::Prior);

    // The report says it: a mocked perception is never hidden.
    runFor(simulation, 1.0);
    robotik::RunRecord const record = robotik::captureRun(simulation, "case", {});
    EXPECT_TRUE(record.perception_mock);
    EXPECT_NE(record.perception.find("truth"), std::string::npos) << record.perception;
    EXPECT_NE(record.perception.find("box: sensed"), std::string::npos) << record.perception;
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, NoisyTruthCanMissAnObject)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        pickAndPlace(
            "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml",
            { { "scenario.perception.fidelity", "noisy_truth" },
              { "scenario.perception.noise.dropout", "1.0" } }),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    for (int i = 0; i < 50; ++i)
    {
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_FALSE(observed(*simulation.mission().getBeliefs().find("red_cube")));
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, ObservedEffectsNeedAFreshObservation)
{
    // With the true poses, every effect is seen again: the plan succeeds.
    {
        PickPlaceScenario logic;
        compages::world::World world;
        robotik::Simulation simulation(
            world,
            pickAndPlace(
                "demos/PickAndPlace/scenarios/"
                "pick_and_place_pddl.scenario.yaml",
                { { "scenario.controller.planner.verify", "observed" } }),
            &logic);
        ASSERT_TRUE(
            simulation.mission().getDiagnostics().planner->spec().observed);
        runFor(simulation, 60.0);
        EXPECT_EQ(simulation.outcome(), robotik::Simulation::Outcome::ControllerSucceeded);
    }
    // A camera without pictures, no true poses: nothing is observed, no step
    // may claim its effects, so the plan cannot succeed.
    {
        PickPlaceScenario logic;
        compages::world::World world;
        DarkView dark;
        robotik::Simulation simulation(
            world,
            pickAndPlace("demos/PickAndPlace/scenarios/"
                         "pick_and_place_pddl.scenario.yaml",
                         { { "scenario.controller.planner.verify", "observed" },
                           { "scenario.perception.fidelity", "sensed" } }),
            &logic);
        dark.attach(simulation.cell().getFeed());
        runFor(simulation, 60.0);
        EXPECT_NE(simulation.outcome(), robotik::Simulation::Outcome::ControllerSucceeded);
    }
}

// ----------------------------------------------------------------------------
//! One arm away from the origin and turned, and a box in front of it.
static char const* const OFFSET_ARM = R"(
id: offset_arm
entities:
  - id: arm
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
    pose: { position: [2.0, 1.0, 0.0], rpy: [0, 0, 1.5707963] }
  - id: box
    type: prop
    shape: { type: box, size: [0.05, 0.05, 0.05] }
    pose: { position: [2.0, 1.5, 0.025] }
)";

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, AWorldFrameKeepsTheBeliefsWhereTheThingsAre)
{
    // A robot that walks writes its beliefs in the world frame: they stay
    // where the objects are while its base moves.
    for (robotik::BeliefFrame const frame :
         { robotik::BeliefFrame::Robot, robotik::BeliefFrame::World })
    {
        bool const world = frame == robotik::BeliefFrame::World;
        robotik::Scenario scenario;
        scenario.mission.id = "offset_arm";
        scenario.mission.perception.fidelity =
            robotik::PerceptionFidelity::Truth;
        scenario.mission.perception.frame = frame;
        scenario.cell =
            robotik::readWorld(robotik::ConfigNode::parse(OFFSET_ARM).take(),
                               ".",
                               testAssets())
                .take();
        auto opened =
            robotik::require(robotik::StandaloneSimulation::open(scenario));
        robotik::Simulation& simulation = opened.simulation();
        simulation.step(robotik::Seconds(0.01));
        robotik::RobotContext const& context =
            simulation.mission().requireContext();
        robotik::Pose const base = context.robot.getBase().pose;
        ASSERT_GT(robotik::norm(base.position), 1.0); // the frames differ
        EXPECT_EQ(robotik::isInBaseFrame(context), !world);
        robotik::Vector3 const truth =
            simulation.cell().requirePose("box").position;
        robotik::Vector3 const belief =
            simulation.mission().getBeliefs().find("box")->position;
        robotik::Vector3 const expected =
            world ? truth : base.inverse() * truth;
        EXPECT_NEAR(robotik::distance(belief, expected).value(), 0.0, 1e-9)
            << world;
        // A skill finds the same point in its base frame either way, and a
        // host draws it at the same place.
        EXPECT_NEAR(robotik::distance(robotik::toBase(context, belief),
                                      base.inverse() * truth)
                        .value(),
                    0.0,
                    1e-9)
            << world;
        EXPECT_NEAR(
            robotik::distance(
                robotik::beliefFrame(simulation.mission()) * belief, truth)
                .value(),
            0.0,
            1e-9)
            << world;
    }
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, AnUnknownBeliefFrameIsALoadError)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile(
                "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"))
            .take();
    ASSERT_TRUE(robotik::overrideValue(
        source, "scenario.perception.frame", robotik::ConfigNode("map")));
    auto const read = robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read);
    EXPECT_NE(
        read.error().find("perception: frame must be robot or world, not 'map'"),
        std::string::npos)
        << read.error();
}

// -----------------------------------------------------------------------------
TEST(PerceptionFidelity, TheScenarioTurnsTheTrackingOfObjectsOn)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile(
                "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"))
            .take();
    auto read = robotik::readScenario(source, testAssets());
    ASSERT_TRUE(read) << read.error();
    EXPECT_FALSE(read.value().mission.perception.tracking);

    ASSERT_TRUE(robotik::overrideValue(
        source, "scenario.perception.tracking", robotik::ConfigNode("true")));
    read = robotik::readScenario(source, testAssets());
    ASSERT_TRUE(read) << read.error();
    EXPECT_TRUE(read.value().mission.perception.tracking);

    EXPECT_EQ(read.value().mission.perception.tracking->smallest_size, 16.0);

    ASSERT_TRUE(robotik::overrideValue(
        source,
        "scenario.perception.tracking",
        robotik::ConfigNode::parse("{ smallest_size: 40 }").take()));
    read = robotik::readScenario(source, testAssets());
    ASSERT_TRUE(read) << read.error();
    ASSERT_TRUE(read.value().mission.perception.tracking);
    EXPECT_EQ(read.value().mission.perception.tracking->smallest_size, 40.0);

    ASSERT_TRUE(robotik::overrideValue(
        source, "scenario.perception.tracking", robotik::ConfigNode("maybe")));
    EXPECT_FALSE(robotik::readScenario(source, testAssets()));
}
