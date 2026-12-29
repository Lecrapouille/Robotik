// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.
//
// controller.decision_period: the tree and the skills decide at their own
// period, the robots move at each step, and the run stays the same from one
// time to the next.

#include "main.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include "PickPlaceScenario.hpp"

#include <string>

// -----------------------------------------------------------------------------
//! @return The pick and place scenario (a behavior tree), with the decision
//!   period written as @p_period in its file.
static robotik::Result<robotik::Scenario> pickAndPlace(char const* p_period)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile("demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"))
            .take();
    if (p_period != nullptr)
    {
        robotik::require(robotik::overrideValue(source, "scenario.controller.decision_period",
                                                robotik::ConfigNode(p_period)));
    }
    return robotik::readScenario(source, testAssets());
}

//! How a run ended.
struct Ending
{
    robotik::Simulation::Outcome outcome;
    double time;
};

// -----------------------------------------------------------------------------
//! Plays a scenario to its end, at most one simulated minute.
static Ending play(robotik::Scenario p_scenario)
{
    PickPlaceScenario logic;
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(std::move(p_scenario), &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 7 });
    while (!simulation.finished() && simulation.time() < robotik::Seconds(60.0))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    return { simulation.outcome(), simulation.time().value() };
}

// -----------------------------------------------------------------------------
TEST(DecisionPeriod, ATreeThatDecidesFiveTimesSlowerStillDoesItsJob)
{
    robotik::Scenario slow = robotik::require(pickAndPlace("0.05"));
    EXPECT_DOUBLE_EQ(slow.mission.controller.decision_period.value(), 0.05);

    Ending const first = play(slow);
    EXPECT_EQ(first.outcome, robotik::Simulation::Outcome::ControllerSucceeded);
    // One thread, one clock: the same run again.
    Ending const again = play(robotik::require(pickAndPlace("0.05")));
    EXPECT_EQ(again.outcome, first.outcome);
    EXPECT_DOUBLE_EQ(again.time, first.time);

    // A decision at each step, as without the key: another run, same job.
    Ending const fast = play(robotik::require(pickAndPlace(nullptr)));
    EXPECT_EQ(fast.outcome, robotik::Simulation::Outcome::ControllerSucceeded);
    EXPECT_NE(fast.time, first.time) << "the period changed nothing";
}

// -----------------------------------------------------------------------------
TEST(DecisionPeriod, AWrongPeriodIsALoadError)
{
    for (char const* wrong : { "-0.1", "fast" })
    {
        auto read = pickAndPlace(wrong);
        ASSERT_FALSE(read) << wrong;
        EXPECT_NE(read.error().find("decision_period"), std::string::npos) << read.error();
    }
}
