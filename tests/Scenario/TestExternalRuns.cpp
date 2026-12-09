// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Another simulator plays the runs of an experiment one after the other on
// one connection: what it is told of each run, and what is recorded.

#include "main.hpp"

#include "RobotIK/Common/Config.hpp"
#include "RobotIK/Package/ExternalRuns.hpp"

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
/// A run of the desk scenario with the input @c approach.
static robotik::ExternalRun deskRun(std::string const& p_approach,
                                    std::uint64_t p_seed)
{
    return robotik::ExternalRun{
        p_approach, "desk", p_seed, [p_approach]()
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
/// @return True when @p p_text holds @p p_part.
static bool has(std::string const& p_text, std::string const& p_part)
{
    return p_text.find(p_part) != std::string::npos;
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, NextTellsEachRunThenNone)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U), deskRun("back", 7U) },
                               { "time" });
    std::string answer = runs.handle(R"({"op": "next"})");
    EXPECT_EQ(answer,
              R"({"run": {"index": 0, "count": 2, "case": "front", )"
              R"("scenario": "desk", "seed": 5, "inputs": {"approach": "front"}}})");
    answer = runs.handle(R"({"op": "reset"})");
    EXPECT_TRUE(has(answer, R"("outcome": "running")")) << answer;
    EXPECT_TRUE(runs.records().empty()) << "the run is recorded at the next";

    answer = runs.handle(R"({"op": "next"})");
    EXPECT_TRUE(has(answer, R"("index": 1, "count": 2, "case": "back")"))
        << answer;
    EXPECT_TRUE(has(answer, R"("seed": 7, "inputs": {"approach": "back"})"))
        << answer;
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_EQ(runs.records()[0].case_id, "front");
    EXPECT_EQ(runs.records()[0].outcome, "interrupted");
    EXPECT_TRUE(runs.records()[0].error.empty());

    EXPECT_EQ(runs.handle(R"({"op": "next"})"), R"({"run": null})");
    ASSERT_EQ(runs.records().size(), 2U);
    EXPECT_EQ(runs.records()[1].case_id, "back");
    EXPECT_TRUE(has(runs.handle(R"({"op": "reset"})"), "no run left to play"));
    EXPECT_TRUE(runs.running());
}

// -----------------------------------------------------------------------------
TEST(ExternalRuns, AResetWithoutSeedKeepsTheSeedOfTheRun)
{
    robotik::ExternalRuns runs({ deskRun("front", 5U) }, {});
    (void)runs.handle(R"({"op": "next"})");
    (void)runs.handle(R"({"op": "reset"})");
    EXPECT_EQ(runs.handle(R"({"op": "quit"})"), "");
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
        runs.handle(R"({"op": "reset", "seed": 9})");
    EXPECT_TRUE(has(answer, R"("outcome": "running")")) << answer;
    (void)runs.handle(R"({"op": "step", "time": 0.1})");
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
        "broken", "desk", 3U, []() -> robotik::Result<robotik::StandaloneSimulation>
        { return robotik::failure("no such world"); } };
    robotik::ExternalRuns runs({ broken, deskRun("back", 7U) }, {});
    std::string const answer = runs.handle(R"({"op": "next"})");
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
        "internal", "desk", std::nullopt, []()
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
    EXPECT_EQ(runs.handle(R"({"op": "next"})"), R"({"run": null})");
    ASSERT_EQ(runs.records().size(), 1U);
    EXPECT_TRUE(has(runs.records()[0].error, "backend: external"))
        << runs.records()[0].error;
}
