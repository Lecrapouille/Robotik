// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "PickPlaceLogic.hpp"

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
TEST(PerceptionFidelity, LegacyOracleKeyStillWorks)
{
    // A scenario without a perception section: only the old key is set.
    robotik::Scenario const always = pickAndPlace(
        "doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml",
        { { "scenario.perception.oracle", "always" } });
    EXPECT_EQ(always.mission.perception.fidelity, robotik::PerceptionFidelity::Truth);
    robotik::Scenario const blind = pickAndPlace(
        "doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml",
        { { "scenario.perception.oracle", "when_blind" } });
    EXPECT_EQ(blind.mission.perception.fidelity, robotik::PerceptionFidelity::Sensed);
    EXPECT_EQ(blind.mission.perception.blind, robotik::PerceptionFidelity::Truth);
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, EachObjectSaysWhereItsBeliefComesFrom)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        pickAndPlace(
            "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml",
            { { "scenario.perception.blind", "sensed" },
              { "scenario.perception.fidelity", "truth" },
              { "scenario.perception.overrides.box", "sensed" } }),
        &logic));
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
    EXPECT_TRUE(record.oracle);
    EXPECT_NE(record.perception.find("truth"), std::string::npos) << record.perception;
    EXPECT_NE(record.perception.find("box: sensed"), std::string::npos) << record.perception;
}

// ----------------------------------------------------------------------------
TEST(PerceptionFidelity, NoisyTruthCanMissAnObject)
{
    PickPlaceLogic logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        pickAndPlace(
            "demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml",
            { { "scenario.perception.blind", "sensed" },
              { "scenario.perception.fidelity", "noisy_truth" },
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
        PickPlaceLogic logic(true, true);
        compages::world::World world;
        robotik::Simulation simulation(
            world,
            pickAndPlace(
                "demos/PickAndPlace/scenarios/"
                "pick_and_place_pddl.scenario.yaml",
                { { "scenario.controller.planner.verify", "observed" } }),
            nullptr,
            &logic);
        ASSERT_TRUE(simulation.mission().planner()->spec().observed);
        runFor(simulation, 60.0);
        EXPECT_EQ(simulation.outcome(), robotik::Simulation::Outcome::ControllerSucceeded);
    }
    // Headless without the true poses, nothing is observed: no step may claim
    // its effects, so the plan cannot succeed.
    {
        PickPlaceLogic logic(true, true);
        compages::world::World world;
        robotik::Simulation simulation(
            world,
            pickAndPlace("demos/PickAndPlace/scenarios/"
                         "pick_and_place_pddl.scenario.yaml",
                         { { "scenario.controller.planner.verify", "observed" },
                           { "scenario.perception.blind", "sensed" } }),
            nullptr,
            &logic);
        runFor(simulation, 60.0);
        EXPECT_NE(simulation.outcome(), robotik::Simulation::Outcome::ControllerSucceeded);
    }
}
