// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include <map>
#include <string>

//! A robot, a desk placed by an input, and a visitor.
static char const* const WORLD = R"(
world:
  id: desk
  entities:
    - { id: robot, type: robot, model: robotik.robots.generic.arm6.robot_6axis }
    - { id: desk, type: prop, shape: { type: box, size: [0.8, 0.4, 0.75] },
        pose: { position: ["${input.desk_x}", 0.0, 0.375] } }
    - id: visitor
      type: actor
      pose: { position: [6.0, 0.0, 0.0] }
      actor: { height: 1.8, walk_speed: 1.2 }
)";

//! The inputs of every test, with one of each kind.
static char const* const INPUTS = R"(
  inputs:
    says_first: { one_of: [nothing, name, all] }
    arrival:    { range: [-1200, 2400], step: 600 }
    host_here:  { one_of: [true, false], default: false }
    speed:      { uniform: [0.8, 1.2] }
    noise:      { normal: { mean: 0.5, sigma: 0.1 } }
    desk_x:     { range: [1.0, 2.0] }
)";

// -----------------------------------------------------------------------------
//! A scenario with these inputs and @p_body, read with these values.
static robotik::Result<robotik::Scenario>
scenarioWith(std::string const& p_body,
             std::map<std::string, std::string, std::less<>> p_given = {})
{
    robotik::ScenarioSource source;
    source.scenario = robotik::ConfigNode::parse(
                          "scenario:\n  id: inputs\n  world: w.world.yaml\n" +
                          std::string(INPUTS) + p_body)
                          .take();
    source.world = robotik::ConfigNode::parse(WORLD).take();
    source.package = ".";
    source.inputs = std::move(p_given);
    return robotik::readScenario(source, testAssets());
}

// -----------------------------------------------------------------------------
//! The error of a scenario that does not load, or empty.
static std::string
loadError(std::string const& p_body,
          std::map<std::string, std::string, std::less<>> p_given = {})
{
    robotik::Result<robotik::Scenario> const scenario =
        scenarioWith(p_body, std::move(p_given));
    return scenario ? std::string() : scenario.error();
}

// -----------------------------------------------------------------------------
TEST(Inputs, EachInputHasADefault)
{
    robotik::Scenario const scenario = scenarioWith("").take();
    robotik::InputValues const& inputs = scenario.mission.inputs;
    ASSERT_EQ(inputs.size(), 6U);
    EXPECT_EQ(inputs.at("says_first").text, "nothing") << "one_of: the first";
    EXPECT_FALSE(inputs.at("says_first").number);
    EXPECT_EQ(inputs.at("arrival").text, "-1200") << "range: the min";
    EXPECT_EQ(inputs.at("host_here").text, "false") << "default:";
    EXPECT_EQ(inputs.at("host_here").number, 0.0);
    EXPECT_EQ(inputs.at("speed").text, "1") << "uniform: the middle";
    EXPECT_EQ(inputs.at("noise").text, "0.5") << "normal: the mean";
    EXPECT_EQ(scenario.inputs.size(), 6U);
}

// -----------------------------------------------------------------------------
TEST(Inputs, TheValuesGoIntoBothFilesAndTheConditions)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  timeout: "${input.arrival}"
  story:
    behaviors:
      wait_then_count:
        parameters: [ seconds ]
        actions: [ { wait: "${seconds}" }, { add: { done: 1 } } ]
    variables: { done: 0 }
    events:
      - id: arrive
        actor: visitor
        start: (> time (input speed))
        actions:
          - call: { behavior: wait_then_count, args: { seconds: "${input.noise}" } }
  assertions:
    - { condition: (= (story_var done) 1), at: 2.0 }
    - (implies (input host_here true) (input says_first all))
    - { condition: (= (input arrival) 1200), phase: always }
)",
                                                    { { "arrival", "1200" },
                                                      { "host_here", "true" },
                                                      { "says_first", "all" },
                                                      { "desk_x", "1.5" } })
                                           .take();
    EXPECT_DOUBLE_EQ(scenario.timeout.value(), 1200.0);
    robotik::EntityDesc const* desk =
        robotik::findEntity(scenario.cell, "desk");
    ASSERT_NE(desk, nullptr);
    EXPECT_DOUBLE_EQ(desk->pose.position.x, 1.5)
        << "the world file reads it too";

    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    while (simulation.time() < robotik::Seconds(2.5))
    {
        simulation.step(robotik::Seconds(0.01));
    }
    simulation.conclude();
    EXPECT_TRUE(simulation.passed());
    for (robotik::Check const& check : simulation.checks())
    {
        EXPECT_EQ(check.verdict, robotik::Check::Verdict::Passed)
            << check.text << ": " << check.detail;
    }
}

// -----------------------------------------------------------------------------
TEST(Inputs, AValueOutsideItsInputIsALoadError)
{
    EXPECT_NE(loadError("", { { "says_first", "nam" } })
                  .find("not one of nothing, name, all"),
              std::string::npos);
    EXPECT_NE(
        loadError("", { { "arrival", "3000" } }).find("outside [-1200, 2400]"),
        std::string::npos);
    EXPECT_NE(
        loadError("", { { "arrival", "100" } }).find("not on a step of 600"),
        std::string::npos);
    EXPECT_NE(
        loadError("", { { "speed", "fast" } }).find("a number is expected"),
        std::string::npos);
    EXPECT_NE(loadError("", { { "arival", "0" } })
                  .find("the scenario has no input 'arival'"),
              std::string::npos);
    EXPECT_NE(loadError("  timeout: \"${input.later}\"\n")
                  .find("'${input.later}': the scenario has no input 'later'"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Inputs, ADeclarationThatDoesNotFitIsALoadError)
{
    auto declared = [](std::string const& p_input)
    {
        robotik::ScenarioSource source;
        source.scenario =
            robotik::ConfigNode::parse(
                "scenario:\n  id: x\n  world: w.world.yaml\n  inputs:\n    " +
                p_input + "\n")
                .take();
        source.world = robotik::ConfigNode::parse(WORLD).take();
        source.package = ".";
        robotik::Result<robotik::Scenario> const scenario =
            robotik::readScenario(source, testAssets());
        return scenario ? std::string() : scenario.error();
    };
    EXPECT_NE(declared("x: { range: [2, 1] }").find("min is greater than max"),
              std::string::npos);
    EXPECT_NE(declared("x: { one_of: [a], range: [0, 1] }")
                  .find("takes one of one_of, range, uniform, normal"),
              std::string::npos);
    EXPECT_NE(
        declared("x: { one_of: [a], defaut: a }").find("unknown key 'defaut'"),
        std::string::npos);
    EXPECT_NE(
        declared("x: { one_of: [a, b], default: c }").find("not one of a, b"),
        std::string::npos);
    EXPECT_NE(declared("\"a b\": { one_of: [a] }").find("a name of letters"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Inputs, ConstraintsRefuseTheValuesThatCannotGoTogether)
{
    std::string const body = R"(
  constraints:
    - (implies (input says_first nothing) (>= (input arrival) 0))
)";
    EXPECT_NE(
        loadError(body).find("break the constraint '(implies (input says_first "
                             "nothing) (>= (input arrival) 0))'"),
        std::string::npos)
        << "the defaults: nothing, -1200";
    EXPECT_EQ(loadError(body, { { "arrival", "0" } }), "");
    EXPECT_EQ(loadError(body, { { "says_first", "name" } }), "");
    EXPECT_NE(loadError("  constraints: [ (input says_first nam) ]\n")
                  .find("input 'says_first' cannot be 'nam'"),
              std::string::npos);
    EXPECT_NE(loadError("  constraints: [ (> (input says_first) 0) ]\n")
                  .find("input 'says_first' is a text"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Inputs, AnAssertionOnAnInputIsCheckedAtLoad)
{
    robotik::Scenario const scenario =
        scenarioWith("  assertions: [ (input says_first nam) ]\n").take();
    robotik::Result<robotik::StandaloneSimulation> const opened =
        robotik::StandaloneSimulation::open(scenario);
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("input 'says_first' cannot be 'nam'"),
              std::string::npos)
        << opened.error();
}

// -----------------------------------------------------------------------------
TEST(Inputs, AnAssertionAppliesToTheRunsItSpeaksOf)
{
    std::string const body = R"(
  story:
    events:
      - id: arrive
        actor: visitor
        start: (> time 0.5)
        actions:
          - say: { id: hello, text: "Hello" }
          - say: { id: bye, text: "Bye" }
  assertions:
    - response: { trigger: (event_started arrive), then: (said visitor hello), within: 1 }
    - for_each: { word: [hello, bye] }
      condition: (said visitor ${word})
      eventually: true
    - { condition: (said visitor hello), eventually: true, when: (input host_here true) }
    - { condition: (not (said visitor hello)), phase: always, when: (input host_here true) }
)";
    for (char const* const host : { "true", "false" })
    {
        robotik::Scenario const scenario =
            scenarioWith(body, { { "host_here", host } }).take();
        ASSERT_EQ(scenario.assertions.size(), 5U);
        auto opened =
            robotik::require(robotik::StandaloneSimulation::open(scenario));
        robotik::Simulation& simulation = opened.simulation();
        simulation.reset(robotik::Seed{ 1U });
        while (simulation.time() < robotik::Seconds(3.0))
        {
            simulation.step(robotik::Seconds(0.01));
        }
        simulation.conclude();
        std::vector<robotik::Check> const& checks = simulation.checks();
        bool const here = std::string(host) == "true";
        for (std::size_t i = 0; i < 4U; ++i)
        {
            EXPECT_EQ(checks[i].verdict,
                      here || i < 3U ? robotik::Check::Verdict::Passed
                                     : robotik::Check::Verdict::NotApplicable)
                << host << ": " << checks[i].text << ": " << checks[i].detail;
        }
        // The last one fails when it applies: the visitor said hello.
        EXPECT_EQ(checks[4].verdict,
                  here ? robotik::Check::Verdict::Failed
                       : robotik::Check::Verdict::NotApplicable)
            << host;
        EXPECT_EQ(simulation.passed(), !here) << host;
    }
}
