// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Another simulator plays a scenario through JSON messages: what it sends,
// what RobotIK answers, what it refuses.

#include "main.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/ExternalSession.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

static char const* const DESK = R"(
world:
  id: desk
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      actuators: { voice: { type: speaker } }
    - { id: desk, type: prop, shape: { type: box, size: [0.8, 0.4, 0.75] } }
    - id: visitor
      type: actor
      actor: { height: 1.75, walk_speed: 1.0 }
)";

static char const* const STORY = R"(
  physics:
    backend: external
    metrics: [ visitor_registered ]
    queries: [ skill_succeeded ]
  story:
    places: { at_desk: { of: desk, at: [-0.5, 0.0] } }
    events:
      - { id: thanks, actor: visitor, start: (said robot hello),
          actions: [ { say: { id: thanks, text: "Thank you", to: robot } } ] }
      - { id: go, actor: visitor, start: (skill_succeeded CheckIn),
          actions: [ { walk_to: at_desk } ] }
  assertions:
    - { name: thanked, condition: (said visitor thanks), eventually: true }
)";

// -----------------------------------------------------------------------------
//! A scenario of the desk world, with @p p_body under scenario.
static robotik::Scenario scenarioWith(std::string const& p_body)
{
    robotik::ScenarioSource source;
    source.scenario =
        robotik::ConfigNode::parse("scenario:\n  id: desk\n" + p_body).take();
    source.world = robotik::ConfigNode::parse(DESK).take();
    source.package = ".";
    return robotik::require(robotik::readScenario(source, testAssets()));
}

// -----------------------------------------------------------------------------
//! @return True when @p p_text holds @p p_part.
static bool has(std::string const& p_text, std::string const& p_part)
{
    return p_text.find(p_part) != std::string::npos;
}

// -----------------------------------------------------------------------------
//! @return A JSON-RPC 2.0 request with id 1.
static std::string call(std::string const& p_method,
                        std::string const& p_params = "{}")
{
    return R"({"jsonrpc": "2.0", "id": 1, "method": ")" + p_method +
           R"(", "params": )" + p_params + "}";
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, OnlyAScenarioOfAnotherSimulatorHasASession)
{
    auto opened = robotik::require(
        robotik::Simulation::open(scenarioWith("  timeout: 1\n")));
    auto const session = robotik::ExternalSession::open(*opened);
    ASSERT_FALSE(session);
    EXPECT_NE(session.error().find("backend: external"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, TheActorsStartWhereTheOtherSimulatorPutsThem)
{
    auto opened =
        robotik::require(robotik::Simulation::open(scenarioWith(STORY)));
    auto session = robotik::require(robotik::ExternalSession::open(*opened));
    std::string const answer = session.handle(
        call("reset", R"({"seed": 3, "poses": {
              "visitor": {"position": [0.5, 5.0, 0.0], "rpy": [0, 0, 3.14159]},
              "desk": {"position": [2.0, 0.0, 0.375]},
              "robot": {"position": [1.0, 1.0, 0.0]},
              "lamp": {"position": [9.0, 9.0, 0.0]}}})"));
    EXPECT_TRUE(has(answer, R"("id": "visitor", "position": [0.5, 5, 0])"))
        << answer;
    EXPECT_TRUE(has(answer, R"("heading": 3.14159)")) << answer;
    EXPECT_TRUE(has(answer, R"("outcome": "running", "passed": null)"))
        << answer;
    EXPECT_NEAR(
        opened->cell().robot().base().pose.position.x, 1.0, 1e-9);
    EXPECT_EQ(opened->seed().value, 3U);
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, TheStoryHearsTheRobotAndReadsTheValues)
{
    auto opened =
        robotik::require(robotik::Simulation::open(scenarioWith(STORY)));
    auto session = robotik::require(robotik::ExternalSession::open(*opened));
    (void)session.handle(
        call("reset", R"({"poses": {"visitor": {"position": [0.5, 0.0, 0.0]},
              "desk": {"position": [2.0, 0.0, 0.375]}}})"));
    std::string answer = session.handle(
        call("step", R"({"time": 0.1, "said": [
              {"speaker": "robot", "id": "hello", "text": "Hello"}]})"));
    for (int i = 2; i < 10; ++i)
    {
        answer += session.handle(call("step", R"({"time": )" +
                                 std::to_string(0.05 * i + 0.05) + "}"));
    }
    EXPECT_TRUE(has(answer,
                    R"({"speaker": "visitor", "id": "thanks", "text": "Thank you", "to": "robot"})"))
        << answer;

    (void)session.handle(
        call("step", R"j({"time": 1.0, "values": {"(skill_succeeded CheckIn)": 1}})j"));
    for (int i = 1; i <= 40; ++i)
    {
        answer = session.handle(call("step", R"({"time": )" +
                                std::to_string(1.0 + 0.1 * i) + "}"));
    }
    EXPECT_NEAR(opened->cell().requirePose("visitor").position.x,
                1.5,
                0.15)
        << "the query the other simulator answered starts the walk; " << answer;

    answer = session.handle(call("conclude"));
    EXPECT_TRUE(has(answer, R"("outcome": "interrupted", "passed": true)"))
        << answer;
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, ARefusedMessageChangesNothing)
{
    auto opened =
        robotik::require(robotik::Simulation::open(scenarioWith(STORY)));
    robotik::Simulation& simulation = *opened;
    auto session = robotik::require(robotik::ExternalSession::open(simulation));
    (void)session.handle(
        call("reset", R"({"poses": {"visitor": {"position": [0.5, 0.0, 0.0]}}})"));
    (void)session.handle(call("step", R"({"time": 0.1})"));

    auto const refused = [&](std::string const& p_message,
                             std::string const& p_why)
    {
        std::string const answer = session.handle(p_message);
        EXPECT_TRUE(has(answer, R"("error": {"code": -3260)")) << answer;
        EXPECT_TRUE(has(answer, p_why)) << answer;
        EXPECT_NEAR(simulation.time().value(), 0.1, 1e-9) << p_message;
        EXPECT_DOUBLE_EQ(simulation.cell().external()->time().value(), 0.1)
            << p_message;
    };
    refused(call("step", R"({"time": 0.2, "poses": {"visitor": {"position": [1, 1, 0]}}})"),
            "is an actor: the story moves it");
    refused(call("step", R"({"time": 0.2, "poses": {"desk": {"position": [1, 1, 0]}}})"),
            "is a prop: it moves only at a reset");
    refused(call("step", R"({"time": 0.2, "values": {"battery": 1}})"),
            "value 'battery': no metric nor query");
    refused(call("step", R"({"time": 0.2, "joints": {"robot": {"elbow": 1}}})"),
            "'robot' has no joint 'elbow'");
    refused(call("step", R"({"time": 0.2, "said": [{"speaker": "visitor", "text": "Hi"}]})"),
            "'visitor' is no robot");
    refused(call("step", R"({"time": 0.1})"), "the time must move forward");
    refused(call("jump"), "unknown method 'jump'");
    refused("[1, 2]", "invalid request");
    refused(R"({"method": "step", "id": 1})", "invalid request");
    EXPECT_DOUBLE_EQ(
        simulation.cell().external()->value("visitor_registered"), 0.0);

    std::string const answer = session.handle(
        call("step", R"({"time": 0.2, "values": {"visitor_registered": 1},
            "joints": {"robot": {"joint2": 0.3}}})"));
    EXPECT_FALSE(has(answer, "error")) << answer;
    EXPECT_TRUE(simulation.evaluate("(= visitor_registered 1)").holds);
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, AQuitHasNoAnswer)
{
    auto opened =
        robotik::require(robotik::Simulation::open(scenarioWith(STORY)));
    auto session = robotik::require(robotik::ExternalSession::open(*opened));
    EXPECT_TRUE(session.running());
    EXPECT_EQ(session.handle(call("quit")), "");
    EXPECT_FALSE(session.running());
}

// -----------------------------------------------------------------------------
TEST(ExternalSession, TheAnswerCarriesTheIdOfTheRequest)
{
    auto opened =
        robotik::require(robotik::Simulation::open(scenarioWith(STORY)));
    auto session = robotik::require(robotik::ExternalSession::open(*opened));
    std::string const answer = session.handle(
        R"({"jsonrpc": "2.0", "id": "a7", "method": "reset"})");
    EXPECT_TRUE(has(answer, R"({"jsonrpc": "2.0", "id": "a7", "result": {"time": 0)"))
        << answer;
    EXPECT_EQ(session.handle(R"({"jsonrpc": "2.0", "method": "step",
                                 "params": {"time": 0.1}})"),
              "")
        << "a notification has no answer";
    EXPECT_NEAR(opened->time().value(), 0.1, 1e-9);
    EXPECT_TRUE(has(session.handle("{oops"), R"("id": null, "error": {"code": -32700)"));
}

//! A scenario logic that fails in the middle of a step, once.
class FailingLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        steps.push_back(p_context.dt.value());
        if (std::exchange(fails, false))
        {
            throw std::runtime_error("the policy gave no number");
        }
    }

    bool fails = false;
    std::vector<double> steps;
};

// -----------------------------------------------------------------------------
TEST(ExternalSession, AFailureOfTheRunIsAnAnswerAndAResetStartsAgain)
{
    FailingLogic logic;
    auto opened = robotik::require(
        robotik::Simulation::open(scenarioWith(STORY), &logic));
    auto session = robotik::require(robotik::ExternalSession::open(*opened));
    (void)session.handle(call("reset"));
    (void)session.handle(call("step", R"({"time": 0.05})"));
    (void)session.handle(call("step", R"({"time": 0.25})"));
    ASSERT_EQ(logic.steps.size(), 2U);
    EXPECT_NEAR(logic.steps[1], 0.2, 1e-12);

    // RobotIK failed on a right message: its own code, and the words.
    logic.fails = true;
    std::string answer = session.handle(call("step", R"({"time": 0.3})"));
    EXPECT_TRUE(has(answer, R"("code": -32603)")) << answer;
    EXPECT_TRUE(has(answer, "the policy gave no number")) << answer;

    // The world is half moved: no step before a reset.
    answer = session.handle(call("step", R"({"time": 0.4})"));
    EXPECT_TRUE(has(answer, R"("code": -32602)")) << answer;
    EXPECT_TRUE(has(answer, "send a reset")) << answer;
    answer = session.handle(call("reset"));
    EXPECT_FALSE(has(answer, "error")) << answer;
    answer = session.handle(call("step", R"({"time": 0.1})"));
    EXPECT_TRUE(has(answer, R"("time": 0.1)")) << answer;
}
