// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The PDDL scenarios of the demos, end to end and headless.

#include "main.hpp"

#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "PainterScenario.hpp"
#include "PickPlaceScenario.hpp"

#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <sstream>

//! Outcome of one planned episode: result, time, plans and causes.
struct PlannedRun
{
    robotik::Simulation::Outcome outcome =
        robotik::Simulation::Outcome::Running;
    bool passed = false;
    double time = 0.0;
    std::vector<std::string> plans;
    std::vector<std::string> causes;
};

// -----------------------------------------------------------------------------
//! Resets, steps until the plan ends, and records the outcome.
static PlannedRun
run(robotik::Simulation& p_simulation, robotik::Seed p_seed, double p_limit)
{
    p_simulation.reset(p_seed);
    while (!p_simulation.finished() &&
           p_simulation.time() < robotik::Seconds(p_limit))
    {
        p_simulation.step(robotik::Seconds(0.01));
    }
    p_simulation.conclude();
    PlannedRun result;
    result.outcome = p_simulation.outcome();
    result.passed = p_simulation.passed();
    result.time = p_simulation.time().value();
    for (robotik::Check const& check : p_simulation.checks())
    {
        EXPECT_EQ(check.verdict, robotik::Check::Verdict::Passed)
            << check.text << ": " << check.detail << " at "
            << check.time.value() << " s";
    }
    robotik::PlanExecutor const* executor =
        p_simulation.mission().getDiagnostics().planner;
    EXPECT_NE(executor, nullptr);
    if (executor != nullptr)
    {
        for (robotik::PlanningRecord const& record : executor->history())
        {
            std::string plan;
            for (robotik::GroundAction const& step : record.result.steps)
            {
                plan += robotik::toPddl(step);
            }
            result.plans.push_back(plan);
            result.causes.push_back(record.cause);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
//! Loads a scenario file from the repository.
static robotik::Scenario scenario(char const* p_file)
{
    return robotik::loadScenario(repoFile(p_file), testAssets()).take();
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, PickAndPlacePlansFromTheGoalAndReplays)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(scenario(
            "demos/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml"), &logic));
    robotik::Simulation& simulation = opened.simulation();
    ASSERT_NE(simulation.mission().getDiagnostics().planner, nullptr);
    EXPECT_EQ(simulation.mission()
                  .getDiagnostics()
                  .planner->getKnowledge()
                  .getObjects()
                  .size(),
              2U);

    PlannedRun const first = run(simulation, robotik::Seed{ 42 }, 60.0);
    EXPECT_EQ(first.outcome, robotik::Simulation::Outcome::ControllerSucceeded);
    EXPECT_TRUE(first.passed);
    ASSERT_EQ(first.plans.size(), 1U);
    EXPECT_EQ(first.causes[0], "start");
    EXPECT_NE(first.plans[0].find("(pick red_cube)"), std::string::npos)
        << first.plans[0];
    EXPECT_NE(first.plans[0].find("(place red_cube box)"), std::string::npos)
        << first.plans[0];
    EXPECT_EQ(simulation.mission().getDiagnostics().planner->done(),
              simulation.mission().getDiagnostics().planner->plan().size());

    // The generated tree runs the bound skills, then checks each step.
    std::string const& tree =
        simulation.mission().getDiagnostics().planner->history().front().tree;
    EXPECT_NE(tree.find("\"Grasp(red_cube)\""), std::string::npos) << tree;
    EXPECT_NE(tree.find("\"Check 2. (pick red_cube)\""), std::string::npos)
        << tree;

    PlannedRun const again = run(simulation, robotik::Seed{ 42 }, 60.0);
    EXPECT_EQ(first.plans, again.plans);
    EXPECT_DOUBLE_EQ(first.time, again.time);
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, PickAndPlaceReplansAroundACameraFailure)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        scenario("demos/PickAndPlace/scenarios/"
                 "pick_and_place_pddl_faults.scenario.yaml"),
        &logic));
    robotik::Simulation& simulation = opened.simulation();

    PlannedRun const result = run(simulation, robotik::Seed{ 7 }, 60.0);
    EXPECT_EQ(result.outcome,
              robotik::Simulation::Outcome::ControllerSucceeded);
    EXPECT_TRUE(result.passed);
    ASSERT_GE(result.plans.size(), 2U);
    EXPECT_NE(result.causes[1].find("Detect(red_cube)"), std::string::npos)
        << result.causes[1];
    EXPECT_NE(result.causes[1].find("unavailable"), std::string::npos)
        << result.causes[1];
    EXPECT_GE(simulation.mission().getDiagnostics().planner->replans(), 1U);

    // --report: the plans and the replans are in the run record.
    robotik::RunRecord const record =
        robotik::captureRun(simulation, "default", {});
    EXPECT_TRUE(record.planner.used);
    EXPECT_EQ(record.planner.plans.size(), result.plans.size());
    EXPECT_EQ(record.planner.replans,
              simulation.mission().getDiagnostics().planner->replans());
    EXPECT_EQ(record.planner.plans[1].cause, result.causes[1]);
    ASSERT_FALSE(record.planner.plans.front().steps.empty());
    EXPECT_EQ(record.planner.plans.front().steps.front(), "(detect red_cube)");
    std::ostringstream json;
    robotik::writeJson(robotik::RunReport{ "x", { record } }, json);
    EXPECT_NE(json.str().find("\"replans\": "), std::string::npos)
        << json.str();
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, PainterLaysTheLayersInOrder)
{
    PainterScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        scenario("demos/Painter/scenarios/painter_pddl.scenario.yaml"),
        &logic));
    robotik::Simulation& simulation = opened.simulation();

    PlannedRun const result = run(simulation, robotik::Seed{ 7 }, 200.0);
    EXPECT_EQ(result.outcome,
              robotik::Simulation::Outcome::ControllerSucceeded);
    EXPECT_TRUE(result.passed);
    ASSERT_EQ(result.plans.size(), 1U);
    std::string const& plan = result.plans[0];
    std::size_t const red = plan.find("(mark red)");
    std::size_t const black = plan.find("(mark black)");
    std::size_t const blue = plan.find("(mark blue)");
    std::size_t const gold = plan.find("(mark gold)");
    ASSERT_NE(gold, std::string::npos) << plan;
    EXPECT_LT(red, black) << plan;
    EXPECT_LT(black, blue) << plan;
    EXPECT_LT(blue, gold) << plan;
    // Four dips, each followed by a rinse: the goal wants a clean brush.
    EXPECT_EQ(simulation.mission().getDiagnostics().planner->plan().size(), 12U)
        << plan;
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, PickAndPlaceGrowsATreeFromTheGoal)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(scenario(
            "demos/PickAndPlace/scenarios/pick_and_place_pabt.scenario.yaml"), &logic));
    robotik::Simulation& simulation = opened.simulation();

    PlannedRun const first = run(simulation, robotik::Seed{ 42 }, 60.0);
    EXPECT_EQ(first.outcome, robotik::Simulation::Outcome::ControllerSucceeded);
    EXPECT_TRUE(first.passed);
    // The goal, then one growth per false condition, back to what holds.
    ASSERT_EQ(first.causes.size(), 3U);
    EXPECT_EQ(first.causes[0], "start");
    EXPECT_EQ(first.causes[1],
              "(in red_cube box) is false: put 1 action(s) under it");
    EXPECT_EQ(first.causes[2],
              "(holding red_cube) is false: put 1 action(s) under it");
    EXPECT_EQ(first.plans[2], "(place red_cube box)(pick red_cube)");

    robotik::PlanExecutor const& executor =
        *simulation.mission().getDiagnostics().planner;
    EXPECT_EQ(executor.done(), 2U);
    ASSERT_EQ(executor.backchain().actions.size(), 2U);
    EXPECT_EQ(executor.backchain().conditions[0].achievers,
              (std::vector<std::size_t>{ 0U }));
    std::string const& tree = executor.history().back().tree;
    EXPECT_NE(tree.find("ReactiveSelector"), std::string::npos) << tree;
    EXPECT_NE(tree.find("\"(holding red_cube)? #2\""), std::string::npos)
        << tree;
    EXPECT_NE(tree.find("\"Grasp(red_cube)\""), std::string::npos) << tree;

    PlannedRun const again = run(simulation, robotik::Seed{ 42 }, 60.0);
    EXPECT_EQ(first.plans, again.plans);
    EXPECT_DOUBLE_EQ(first.time, again.time);
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, ARoleChoosesAGrafcetATreeOrAPlan)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        scenario("demos/PickAndPlace/scenarios/"
                 "pick_and_place_role.scenario.yaml"),
        &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 42 });
    while (!simulation.finished() && simulation.time() < robotik::Seconds(60.0))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    simulation.conclude();
    EXPECT_TRUE(simulation.passed());
    auto const attempts = simulation.mission().getDiagnostics().attempts;
    ASSERT_EQ(attempts.size(), 3U);
    using Result = robotik::Attempt::Result;
    EXPECT_EQ(attempts[0].goal, "(in red_cube box)");
    EXPECT_EQ(attempts[0].method, "pick_and_place.grafcet.json");
    EXPECT_EQ(attempts[0].result, Result::Reached);
    // The camera is lost: the short tree fails, the planner goes on.
    EXPECT_EQ(attempts[1].goal, "(in green_cube box)");
    EXPECT_EQ(attempts[1].method, "quick_pick.bt.yaml");
    EXPECT_EQ(attempts[1].result, Result::Failed);
    EXPECT_EQ(attempts[2].method, "plan");
    EXPECT_EQ(attempts[2].result, Result::Reached);
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, PlannerRefusesAnUnknownMethod)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile("demos/PickAndPlace/scenarios/"
                     "pick_and_place_pabt.scenario.yaml"))
            .take();
    EXPECT_TRUE(robotik::overrideValue(source,
                                       "scenario.controller.planner.method",
                                       robotik::ConfigNode("magic")));
    EXPECT_FALSE(robotik::readScenario(source, testAssets()));
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, ScenarioRefusesATreeAndAPlanner)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile("demos/PickAndPlace/scenarios/"
                     "pick_and_place_pddl.scenario.yaml"))
            .take();
    EXPECT_TRUE(robotik::overrideValue(
        source,
        "scenario.controller.behavior_tree",
        robotik::ConfigNode("scenarios/pick_and_place.bt.yaml")));
    EXPECT_FALSE(robotik::readScenario(source, testAssets()));
}

// -----------------------------------------------------------------------------
TEST(PlannerScenario, BeliefAssertionsSeeAWrongLabelWhenItHappens)
{
    PickPlaceScenario logic;
    auto opened = robotik::require(robotik::StandaloneSimulation::open(scenario(
            "demos/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml"), &logic));
    robotik::Simulation& simulation = opened.simulation();
    robotik::SimulatedMission& mission = simulation.mission();
    robotik::Condition const agrees =
        robotik::compileCondition("(= (believed (holding red_cube)) "
                     "(holding gripper red_cube))", mission.vocabulary())
            .take();
    robotik::Condition const error =
        robotik::compileCondition("(belief_error red_cube)", mission.vocabulary()).take();
    EXPECT_FALSE(robotik::compileCondition("(believed (no_such_predicate x))", mission.vocabulary()));
    EXPECT_FALSE(robotik::compileCondition("(believed holding red_cube)", mission.vocabulary()));

    // Before the grasp: the robot sees the cube where it is.
    simulation.reset(robotik::Seed{ 42 });
    simulation.step(robotik::Seconds(0.01));
    robotik::Evaluation const seen = robotik::evaluate(error, mission.metrics());
    ASSERT_TRUE(seen.known) << seen.detail;
    EXPECT_LT(seen.value, 1e-6);

    // Step until the cup holds the cube and says so.
    auto* cup = mission.cell()
                    .robot()
                    .getActuators()
                    .findFirst<robotik::VacuumGripper>();
    ASSERT_NE(cup, nullptr);
    while (cup->getLabel().empty() &&
           simulation.time() < robotik::Seconds(30.0))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    ASSERT_EQ(cup->getLabel(), "red_cube");
    EXPECT_TRUE(robotik::evaluate(agrees, mission.metrics()).holds);
    // Carried: nobody tracks its belief.
    EXPECT_FALSE(robotik::evaluate(error, mission.metrics()).known);

    // A wrong label: the robot believes it holds something else.
    cup->setLabel("box");
    EXPECT_FALSE(robotik::evaluate(agrees, mission.metrics()).holds);
}
