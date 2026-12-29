// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Another simulator plays the runs of an experiment one after the other on
// one connection: what it is told of each run, and what is recorded.

#include "main.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/ExternalRuns.hpp"

#include <string>
#include <vector>

static char const* const DESK = R"(
world:
  id: desk
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
    - id: visitor
      type: actor
      actor: { height: 1.75, walk_speed: 1.0 }
)";

static char const* const SCENARIO = R"(
scenario:
  id: desk
  physics: { backend: external }
  inputs:
    approach: { one_of: [front, back] }
  assertions:
    - { name: met, condition: (said robot hello), eventually: true }
)";

// -----------------------------------------------------------------------------
//! A run of the desk scenario with the input @c approach.
static robotik::ExternalRun deskRun(std::string const& p_approach,
                                    std::uint64_t p_seed)
{
    return robotik::ExternalRun{
        p_approach, "desk", p_seed, { { "approach", p_approach } }, [p_approach]()
        {
            robotik::ScenarioSource source;
            source.scenario = robotik::ConfigNode::parse(SCENARIO).take();
            source.world = robotik::ConfigNode::parse(DESK).take();
            source.package = ".";
            source.inputs = { { "approach", p_approach } };
            return robotik::StandaloneSimulation::open(robotik::require(
                robotik::readScenario(source, testAssets())));
        } };
}

// -----------------------------------------------------------------------------
//! A JSON-RPC 2.0 request of id 1; @p p_params is a JSON object or empty.
static std::string rpc(std::string const& p_method,
                       std::string const& p_params = "")
{
    return R"({"jsonrpc": "2.0", "id": 1, "method": ")" + p_method + "\"" +
           (p_params.empty() ? "" : ", \"params\": " + p_params) + "}";
}

// -----------------------------------------------------------------------------
//! The answer to a request of id 1 (@ref rpc).
static std::string result(std::string const& p_result)
{
    return R"({"jsonrpc": "2.0", "id": 1, "result": )" + p_result + "}";
}

// -----------------------------------------------------------------------------
//! A refusal of wrong params of a request of id 1 (@ref rpc).
static std::string refused(std::string const& p_message)
{
    return R"({"jsonrpc": "2.0", "id": 1, "error": {"code": -32602, "message": ")" +
           p_message + "\"}}";
}

// -----------------------------------------------------------------------------
//! @return True when @p p_text holds @p p_part.
static bool has(std::string const& p_text, std::string const& p_part)
{
    return p_text.find(p_part) != std::string::npos;
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, NextTellsEachRunThenNone)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U), deskRun("back", 7U) },
                               { "time" });
    std::string answer = runs.handle(rpc("next"));
    EXPECT_EQ(answer,
              result(R"({"run": {"index": 0, "count": 2, "case": "front", )"
                     R"("scenario": "desk", "seed": 5, "inputs": {"approach": "front"}}})"));
    answer = runs.handle(rpc("reset"));
    EXPECT_TRUE(has(answer, R"("outcome": "running")")) << answer;
    EXPECT_TRUE(runs.records().empty()) << "the run is recorded at the next";

    answer = runs.handle(rpc("next"));
    EXPECT_TRUE(has(answer, R"("index": 1, "count": 2, "case": "back")"))
        << answer;
    EXPECT_TRUE(has(answer, R"("seed": 7, "inputs": {"approach": "back"})"))
        << answer;
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_EQ(runs.records()[0].case_id, "front");
    EXPECT_EQ(runs.records()[0].outcome, "interrupted");
    EXPECT_TRUE(runs.records()[0].error.empty());

    EXPECT_EQ(runs.handle(rpc("next")), result(R"({"run": null})"));
    ASSERT_EQ(runs.records().size(), 2U);
    EXPECT_EQ(runs.records()[1].case_id, "back");
    EXPECT_TRUE(has(runs.handle(rpc("reset")), "no run left to play"));
    EXPECT_TRUE(runs.running());
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, AResetWithoutSeedKeepsTheSeedOfTheRun)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U) }, {});
    (void)runs.handle(rpc("next"));
    (void)runs.handle(rpc("reset"));
    EXPECT_EQ(runs.handle(rpc("quit")), "");
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_EQ(runs.records()[0].seed, 5U);
    EXPECT_FALSE(runs.running());
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, AClientThatNeverAsksPlaysTheFirstRun)
{
    std::vector<std::string> recorded;
    robotik::ExternalRuns runs(
        { deskRun("front", 5U), deskRun("back", 7U) },
        {},
        [&recorded](robotik::RunRecord const& p_record,
                    robotik::Simulation const* p_simulation)
        {
            recorded.push_back(p_record.case_id +
                               (p_simulation != nullptr ? " played" : " not"));
        });
    std::string const answer =
        runs.handle(rpc("reset", R"({"seed": 9})"));
    EXPECT_TRUE(has(answer, R"("outcome": "running")")) << answer;
    (void)runs.handle(rpc("step", R"({"time": 0.1})"));
    runs.finish();
    ASSERT_EQ(runs.records().size(), 2U);
    EXPECT_EQ(runs.records()[0].seed, 9U);
    EXPECT_TRUE(runs.records()[0].error.empty());
    EXPECT_EQ(runs.records()[1].error,
              "not played: the other simulator left first");
    EXPECT_EQ(recorded, (std::vector<std::string>{ "front played", "back not" }));
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, ARunThatDoesNotOpenIsRecordedAndSkipped)
{
    robotik::ExternalRun broken{
        "broken", "desk", 3U, {}, []() -> robotik::Result<robotik::StandaloneSimulation>
        { return robotik::failure("no such world"); } };
    robotik::ExternalRuns runs({ broken, deskRun("back", 7U) }, {});
    std::string const answer = runs.handle(rpc("next"));
    EXPECT_TRUE(has(answer, R"("index": 1, "count": 2, "case": "back")"))
        << answer;
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_EQ(runs.records()[0].case_id, "broken");
    EXPECT_EQ(runs.records()[0].seed, 3U);
    EXPECT_EQ(runs.records()[0].error, "no such world");
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, AScenarioOfThisSimulatorIsRecordedAndSkipped)
{
    robotik::ExternalRun internal{
        "internal", "desk", std::nullopt, {}, []()
        {
            robotik::ScenarioSource source;
            source.scenario = robotik::ConfigNode::parse(
                                  "scenario:\n  id: desk\n  timeout: 1\n")
                                  .take();
            source.world = robotik::ConfigNode::parse(DESK).take();
            source.package = ".";
            return robotik::StandaloneSimulation::open(robotik::require(
                robotik::readScenario(source, testAssets())));
        } };
    robotik::ExternalRuns runs({ internal }, {});
    EXPECT_EQ(runs.handle(rpc("next")), result(R"({"run": null})"));
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_TRUE(has(runs.records()[0].error, "backend: external"))
        << runs.records()[0].error;
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, RunsListsEveryRunWithoutOpeningOne)
{
    int opened = 0;
    robotik::ExternalRun counted = deskRun("front", 5U);
    counted.open = [&opened, open = counted.open]()
    {
        ++opened;
        return open();
    };
    robotik::ExternalRun scenario_seed{ "default", "desk", std::nullopt, {}, {} };
    robotik::ExternalRuns runs({ counted, scenario_seed }, {});
    EXPECT_EQ(runs.handle(rpc("runs")),
              result(R"({"runs": [{"index": 0, "count": 2, "case": "front", )"
                     R"("scenario": "desk", "seed": 5, "inputs": {"approach": "front"}}, )"
                     R"({"index": 1, "count": 2, "case": "default", )"
                     R"("scenario": "desk", "seed": null, "inputs": {}}]})"));
    EXPECT_EQ(opened, 0);
    EXPECT_TRUE(runs.records().empty());
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, NextOfAnIndexPlaysThatRunAgainAndTheNextFollowsIt)
{
    robotik::ExternalRuns runs(
        { deskRun("front", 5U), deskRun("back", 7U), deskRun("front", 9U) },
        {});
    std::string answer = runs.handle(rpc("next", R"({"index": 1})"));
    EXPECT_TRUE(has(answer, R"("index": 1, "count": 3, "case": "back")"))
        << answer;
    answer = runs.handle(rpc("next", R"({"index": 1})"));
    EXPECT_TRUE(has(answer, R"("index": 1, "count": 3, "case": "back")"))
        << answer;
    answer = runs.handle(rpc("next"));
    EXPECT_TRUE(has(answer, R"("index": 2, "count": 3, "case": "front")"))
        << answer;
    runs.finish();
    std::vector<std::string> recorded;
    for (robotik::RunRecord const& record : runs.records())
    {
        recorded.push_back(record.case_id +
                           std::to_string(record.seed) +
                           (record.error.empty() ? " played" : " not"));
    }
    EXPECT_EQ(recorded,
              (std::vector<std::string>{
                  "back7 played", "back7 played", "front9 played" }))
        << "a client that chose its runs leaves the others unrecorded";
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, NextRefusesAnIndexOutOfTheRuns)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U) }, {});
    EXPECT_EQ(runs.handle(rpc("next", R"({"index": 1})")),
              refused("no run of index 1: there are 1 runs"));
    EXPECT_TRUE(has(runs.handle(rpc("next", R"({"index": -1})")), "error"));
    EXPECT_TRUE(runs.records().empty());
    std::string const answer = runs.handle(rpc("next"));
    EXPECT_TRUE(has(answer, R"("index": 0, "count": 1, "case": "front")"))
        << answer;
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, NextOfAnIndexThatDoesNotOpenAnswersItsError)
{
    robotik::ExternalRun broken{
        "broken", "desk", 3U, {}, []() -> robotik::Result<robotik::StandaloneSimulation>
        { return robotik::failure("no such world"); } };
    robotik::ExternalRuns runs({ deskRun("front", 5U), broken }, {});
    EXPECT_EQ(runs.handle(rpc("next", R"({"index": 1})")),
              refused("no such world"));
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_EQ(runs.records()[0].error, "no such world");
    EXPECT_TRUE(has(runs.handle(rpc("reset")), "no run left to play"));
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, ANotificationGetsNoAnswer)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U), deskRun("back", 7U) },
                               {});
    EXPECT_EQ(runs.handle(R"({"jsonrpc": "2.0", "method": "next"})"), "");
    std::string const answer = runs.handle(rpc("next"));
    EXPECT_TRUE(has(answer, R"("id": 1, "result": {"run": {"index": 1)"))
        << answer;
}
