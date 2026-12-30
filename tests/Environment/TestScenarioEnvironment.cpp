// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "PickPlaceScenario.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Simulation/Learning/ScenarioEnvironment.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

// -----------------------------------------------------------------------------
//! @return A pick-and-place scenario of the demo.
static robotik::Scenario pickAndPlace(char const* p_file)
{
    return robotik::loadScenario(repoFile(std::string("demos/PickAndPlace/scenarios/") + p_file),
                                 testAssets())
        .take();
}

// -----------------------------------------------------------------------------
TEST(ScenarioEnvironment, MovesTheJointsAndRewardsTheConditions)
{
    // Opens the scenario, then makes the environment of its only robot,
    // rewarded when the cube is in the box.
    auto opened = robotik::require(
        robotik::Simulation::open(pickAndPlace("pick_and_place.rl.yaml")));
    robotik::ScenarioTask spec;
    spec.observations = { "(inside red_cube box)" };
    spec.rewards = { "(inside red_cube box)" };
    spec.weights = { 1.0 };
    spec.timing.max_steps = 3;
    std::unique_ptr<robotik::SimulationEnvironment> environment =
        robotik::require(
            robotik::openScenarioEnvironment(std::move(opened), spec));
    std::vector<float> observation(environment->observationSize());
    environment->reset(robotik::Seed(1), observation);

    // The joints, their speeds, then the condition.
    std::size_t const joints =
        environment->simulation().cell().robot().joints().countJoints();
    ASSERT_GT(joints, 0U);
    EXPECT_EQ(environment->actionSize(), joints);
    EXPECT_EQ(environment->observationSize(), 2U * joints + 1U);

    // The action is the target of each joint: the first joint goes there.
    std::vector<float> action(observation.begin(), observation.begin() + joints);
    float const start = action[0];
    action[0] += 0.2F;
    robotik::StepResult result{};
    for (int i = 0; i < 3; ++i)
    {
        result = environment->step(action, observation);
    }
    // It moves toward the target (0.15 s is not enough to reach it).
    EXPECT_GT(observation[0], start + 0.01F);
    EXPECT_EQ(result.reward, 0.0F); // The cube is not in the box.
    EXPECT_EQ(result.end, robotik::EpisodeEnd::TimeLimit);
}

// -----------------------------------------------------------------------------
TEST(ScenarioEnvironment, RefusesWhatDoesNotFit)
{
    robotik::ScenarioTask spec;
    spec.rewards = { "(inside red_cube box)" };
    auto weightless = robotik::openScenarioEnvironment(
        robotik::require(
            robotik::Simulation::open(pickAndPlace("pick_and_place.rl.yaml"))),
        spec);
    ASSERT_FALSE(weightless);
    EXPECT_NE(weightless.error().find("one weight per reward"), std::string::npos);

    spec = {};
    spec.robot = "nobody";
    auto unknown = robotik::openScenarioEnvironment(
        robotik::require(
            robotik::Simulation::open(pickAndPlace("pick_and_place.rl.yaml"))),
        spec);
    ASSERT_FALSE(unknown);
    EXPECT_NE(unknown.error().find("'nobody'"), std::string::npos);

    // A typo stops the open: it is not a reward of zero for ever.
    spec = {};
    spec.rewards = { "(insid red_cube box)" };
    spec.weights = { 1.0 };
    auto typo = robotik::openScenarioEnvironment(
        robotik::require(
            robotik::Simulation::open(pickAndPlace("pick_and_place.rl.yaml"))),
        spec);
    ASSERT_FALSE(typo);
    EXPECT_NE(typo.error().find("reward"), std::string::npos) << typo.error();

    // The same rule for the periods as every environment.
    spec = {};
    spec.timing.control_period = robotik::Seconds(0.015);
    auto odd = robotik::openScenarioEnvironment(
        robotik::require(
            robotik::Simulation::open(pickAndPlace("pick_and_place.rl.yaml"))),
        spec);
    ASSERT_FALSE(odd);
    EXPECT_NE(odd.error().find("whole number"), std::string::npos);

    // The behavior tree runs skills that reserve the arm: the actions would
    // be refused, so the scenario is.
    PickPlaceScenario logic;
    auto held = robotik::openScenarioEnvironment(
        robotik::require(robotik::Simulation::open(
            pickAndPlace("pick_and_place.scenario.yaml"), &logic)),
        {});
    ASSERT_FALSE(held);
    EXPECT_NE(held.error().find(".rl.yaml"), std::string::npos) << held.error();
}
