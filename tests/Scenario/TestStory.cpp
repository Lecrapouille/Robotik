// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"
#include "RobotIK/Simulation/Story/StoryWorld.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"

#include "Compages/World/World.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>

#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

//! A robot at the origin, a desk, and two people far from it (headless: no
//! model, a box stands in for the second one).
static char const* const HALL = R"(
world:
  id: hall
  entities:
    - { id: robot, type: robot, model: robotik.robots.generic.arm6.robot_6axis }
    - { id: desk, type: prop, shape: { type: box, size: [0.8, 0.4, 0.75] },
        pose: { position: [1.5, 0.0, 0.375] } }
    - id: visitor
      type: actor
      pose: { position: [6.0, 0.0, 0.0], rpy: [0.0, 0.0, 3.14159] }
      actor: { height: 1.8, walk_speed: 1.2, run_speed: 3.0 }
    - id: child
      type: actor
      shape: { type: box, size: [0.3, 0.3, 1.2] }
      pose: { position: [6.0, 2.0, 0.0] }
      actor: { height: 1.2, walk_speed: 0.9 }
)";

// -----------------------------------------------------------------------------
//! A scenario with this story and these assertions, read as a file would be.
static robotik::Result<robotik::Scenario>
scenarioWith(std::string const& p_body)
{
    robotik::ScenarioSource source;
    source.scenario =
        robotik::ConfigNode::parse("scenario:\n  id: story\n" + p_body).take();
    source.world = robotik::ConfigNode::parse(HALL).take();
    source.package = ".";
    return robotik::readScenario(source, testAssets());
}

// -----------------------------------------------------------------------------
//! The message of a scenario read without error but refused when its
//! mission is built (with @p_logic, if any); empty when it is built.
static std::string buildError(std::string const& p_body,
                              robotik::ScenarioLogic* p_logic = nullptr)
{
    robotik::Scenario const scenario = scenarioWith(p_body).take();
    compages::world::World world;
    try
    {
        robotik::Simulation simulation(world, scenario, nullptr, p_logic);
    }
    catch (std::exception const& p_error)
    {
        return p_error.what();
    }
    return {};
}

// -----------------------------------------------------------------------------
//! Steps until the run ends or @p_limit.
static void runFor(robotik::Simulation& p_simulation, double p_limit)
{
    while (!p_simulation.finished() &&
           p_simulation.time() < robotik::Seconds(p_limit))
    {
        p_simulation.step(robotik::Seconds(0.01));
    }
    p_simulation.conclude();
}

// -----------------------------------------------------------------------------
//! The log of the story, one line each, for a failed expectation.
static std::string logOf(robotik::Simulation const& p_simulation)
{
    std::string text;
    for (std::string const& line : p_simulation.mission().story()->log())
    {
        text += line + '\n';
    }
    return text;
}

// -----------------------------------------------------------------------------
TEST(Story, ReadsEveryActionKeyword)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    places: { door: [6.0, 0.0], desk_front: [2.2, 0.0] }
    variables: { checked_in: 0, queue: 0 }
    events:
      - id: everything
        actor: visitor
        start: (> time 1)
        after: other
        delay: 0.5
        repeat: forever
        interrupt: true
        stop_when: (> time 50)
        actions:
          - walk_to: desk_front
          - run_to: { target: robot, distance: 1.2, timeout: 9 }
          - follow_path: { points: [door, [3.0, 1.0], robot.tool0], loop: true, gait: run, speed: 2.0 }
          - follow: { target: child, distance: 1.5, until: (> time 9) }
          - turn_to: robot
          - turn_to: { heading: 1.57 }
          - wait: [1, 3]
          - wait_until: { condition: (event_done other), timeout: 4 }
          - say: { id: hello, text: "Hello, I have a meeting", to: robot }
          - say: Thank you
          - play: { clip: wave, duration: 1.5, loop: true }
          - expression: { name: smile, weight: 0.7, duration: 2 }
          - teleport: { position: [6.0, 0.0, 0.0], rpy: [0, 0, 3.14] }
          - show: false
          - hide: false
          - set: { checked_in: 1 }
          - add: { queue: -1 }
          - start: [other]
          - stop: other
          - choose:
              - { weight: 2, actions: [ { wait: 1 } ] }
              - { actions: [ { say: Bye } ] }
      - id: other
        actions: [ { wait: 1 } ]
)")
                                           .take();
    robotik::StorySpec const& story = scenario.mission.story;
    ASSERT_EQ(story.events.size(), 2U);
    EXPECT_DOUBLE_EQ(story.places.at("desk_front").point.x, 2.2);
    EXPECT_DOUBLE_EQ(story.variables.at("checked_in"), 0.0);
    robotik::StoryEvent const& event = story.events[0];
    EXPECT_EQ(event.repeat, 0U);
    EXPECT_TRUE(event.interrupt);
    EXPECT_EQ(event.after, std::vector<std::string>{ "other" });
    using Type = robotik::StoryAction::Type;
    std::vector<Type> const types = {
        Type::WalkTo,   Type::WalkTo, Type::FollowPath, Type::Follow,
        Type::TurnTo,   Type::TurnTo, Type::Wait,       Type::WaitUntil,
        Type::Say,      Type::Say,    Type::Play,       Type::Expression,
        Type::Teleport, Type::Show,   Type::Show,       Type::Set,
        Type::Add,      Type::Start,  Type::Stop,       Type::Choose
    };
    ASSERT_EQ(event.actions.size(), types.size());
    for (std::size_t i = 0; i < types.size(); ++i)
    {
        EXPECT_EQ(event.actions[i].type, types[i]) << event.actions[i].where;
    }
    EXPECT_EQ(event.actions[1].gait, robotik::Gait::Run);
    EXPECT_DOUBLE_EQ(event.actions[1].distance.value(), 1.2);
    ASSERT_EQ(event.actions[2].targets.size(), 3U);
    EXPECT_TRUE(event.actions[2].targets[1].point.has_value());
    EXPECT_DOUBLE_EQ(event.actions[2].speed->value(), 2.0);
    EXPECT_DOUBLE_EQ(event.actions[5].heading->value(), 1.57);
    EXPECT_DOUBLE_EQ(event.actions[6].duration_max.value(), 3.0);
    EXPECT_EQ(event.actions[8].name, "hello");
    EXPECT_EQ(event.actions[9].name, "everything_10")
        << "a say without id gets one";
    EXPECT_DOUBLE_EQ(event.actions[13].value, 0.0) << "show: false";
    EXPECT_DOUBLE_EQ(event.actions[14].value, 1.0) << "hide: false shows";
    ASSERT_EQ(event.actions[19].branches.size(), 2U);
    EXPECT_DOUBLE_EQ(event.actions[19].branches[0].weight, 2.0);
}

// -----------------------------------------------------------------------------
TEST(Story, LoadErrorsNameTheEventAndTheAction)
{
    auto error = [](std::string const& p_story)
    {
        robotik::Result<robotik::Scenario> const read = scenarioWith(p_story);
        return read ? std::string() : read.error();
    };
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actor: desk, actions: [ { wait: 1 } ] } ]
)")
                  .find("is no entity of type actor"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { walk_to: nowhere } ] } ]
)")
                  .find("'nowhere' is no place nor entity"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actions: [ { set: { score: 1 } } ] } ]
)")
                  .find("not declared in story.variables"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actions: [ { say: hi } ] } ]
)")
                  .find("needs the 'actor:'"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, strat: (> time 1), actions: [ { wait: 1 } ] } ]
)")
                  .find("did you mean 'start'"),
              std::string::npos);
    for (char const* const count : { "0", "2.5", "-1", "1e20" })
    {
        EXPECT_NE(error(std::string(R"(
  story:
    events: [ { id: a, repeat: )") +
                        count + R"(, actions: [ { wait: 1 } ] } ]
)")
                      .find("repeat is a whole count"),
                  std::string::npos)
            << "repeat: " << count;
    }

    // Events that wait for each other never start: refused, with the loop.
    std::string const loop = error(R"(
  story:
    events:
      - { id: a, after: c, actions: [ { wait: 1 } ] }
      - { id: b, after: a, actions: [ { wait: 1 } ] }
      - { id: c, after: b, actions: [ { wait: 1 } ] }
)");
    EXPECT_NE(loop.find("a loop that never starts (a -> c -> b -> a)"),
              std::string::npos)
        << loop;
    // A start action may start one of them without its after: no loop then.
    EXPECT_EQ(error(R"(
  story:
    events:
      - { id: a, after: b, actions: [ { wait: 1 } ] }
      - { id: b, after: a, actions: [ { wait: 1 } ] }
      - { id: kick, actions: [ { start: a } ] }
)"),
              "");

    // A keyword that is not built in may be added by a scenario logic: the
    // mission refuses it when it is built, if no logic added it.
    std::string const unknown = buildError(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { jump: robot } ] } ]
)");
    EXPECT_NE(unknown.find("event 'a', action 1 (jump)"), std::string::npos)
        << unknown;
    EXPECT_NE(unknown.find("walk_to"), std::string::npos)
        << "lists the known actions: " << unknown;

    // A condition is compiled when the cell is built: a typo is a load error.
    robotik::Scenario const typo = scenarioWith(R"(
  story:
    events: [ { id: a, start: (> tme 1), actions: [ { wait: 1 } ] } ]
)")
                                       .take();
    compages::world::World world;
    EXPECT_THROW(robotik::Simulation(world, typo), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(Story, APlaceWithoutAtIsWhereItsEntityStands)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  timeout: 20
  stop_when: (event_done arrive)
  story:
    places: { desk_place: { of: desk } }
    events:
      - { id: arrive, actor: visitor, actions: [ { walk_to: { target: desk_place, distance: 0.5 } } ] }
  assertions:
    - { condition: (event_done arrive), eventually: true }
    - { condition: (at visitor desk_place 0.6) }
)")
                                           .take();
    robotik::StoryPlace const& place =
        scenario.mission.story.places.at("desk_place");
    EXPECT_EQ(place.of, "desk");
    EXPECT_DOUBLE_EQ(place.point.x, 0.0);
    EXPECT_DOUBLE_EQ(place.point.y, 0.0);
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 20.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    robotik::Vector3 const visitor =
        simulation.cell().requirePose("visitor").position;
    EXPECT_NEAR(visitor.x, 1.5 + 0.5, 0.15)
        << "the visitor stops 0.5 m before the desk at (1.5, 0)";
}

// -----------------------------------------------------------------------------
TEST(Story, AnActorWalksToAPlaceTurnsAndSpeaks)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  timeout: 20
  stop_when: (event_done arrive)
  story:
    places: { desk_front: [2.2, 0.0] }
    events:
      - id: arrive
        actor: visitor
        start: (> time 1)
        actions:
          - walk_to: desk_front
          - turn_to: robot
          - say: { id: hello, text: "Hello, I have a meeting at ten", to: robot }
  assertions:
    - { condition: (event_done arrive), eventually: true }
    - { condition: (said visitor hello), eventually: true }
    - { condition: (at visitor desk_front 0.15) }
    - { condition: (< (heading_error visitor robot) 0.1) }
    - { condition: (not (event_started arrive)), at: 0.9 }
    - { condition: (> (actor_speed visitor) 1.0), at: 3.0 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 20.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    // 3.8 m at 1.2 m/s, after 1 s: then the turn and six words at 2.5 a second.
    EXPECT_GT(simulation.time().value(), 1.0 + 3.8 / 1.2);
    EXPECT_LT(simulation.time().value(), 10.0);
    ASSERT_EQ(simulation.mission().story()->utterances().size(), 1U);
    EXPECT_EQ(simulation.mission().story()->utterances()[0].to, "robot");
}

// -----------------------------------------------------------------------------
TEST(Story, TheTruthMockPutsTheShownActorsInTheBeliefs)
{
    auto read = scenarioWith(R"(
  timeout: 10
  perception: { fidelity: truth }
  story:
    places: { desk_front: [2.2, 0.0] }
    events:
      - id: arrive
        actor: visitor
        actions:
          - walk_to: desk_front
      - id: leave
        actor: child
        actions:
          - hide: true
  assertions:
    - { condition: (< (belief_error visitor) 0.05), at: 1.5 }
)");
    ASSERT_TRUE(read) << read.error();
    robotik::Scenario const scenario = read.take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 2.0);
    robotik::Beliefs const& beliefs = simulation.mission().getBeliefs();
    robotik::WorldPerson const* visitor = beliefs.findPerson("visitor");
    ASSERT_NE(visitor, nullptr);
    EXPECT_EQ(visitor->source, robotik::BeliefSource::Truth);
    // Walks toward the robot at the origin at 1.2 m/s.
    EXPECT_NEAR(
        robotik::approachSpeed(*visitor, robotik::Vector3::ZERO).value(),
        1.2,
        0.05);
    // Hidden in the first step: the robot saw the child once, no more.
    robotik::WorldPerson const* child = beliefs.findPerson("child");
    ASSERT_NE(child, nullptr);
    EXPECT_LT(child->seen.value(), 0.05);
    EXPECT_GT(visitor->seen.value(), 1.9);
    auto const error = simulation.evaluate("(belief_error visitor)");
    EXPECT_TRUE(error.known) << error.detail;
    EXPECT_LT(error.value, 0.05); // one step late: 1.2 m/s x 0.01 s
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, EventsChainRepeatAndCancel)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  timeout: 30
  story:
    variables: { visits: 0 }
    events:
      # No start: at once, three times in a row; each run waits 1 s and counts.
      - id: tick
        repeat: 3
        actions: [ { wait: 1 }, { add: { visits: 1 } } ]
      # Rising edge: starts again only when its condition falls and rises.
      - id: edge
        start: (> (story_var visits) 0)
        repeat: forever
        actions: [ { wait: 0.1 } ]
      - id: after_two
        start: (>= (story_var visits) 2)
        after: tick
        actions: [ { start: walk }, { wait: 0.5 } ]
      - id: walk
        actor: visitor
        start: (> time 100)
        actions: [ { walk_to: [0.0, 5.0] } ]
      - id: stop_walk
        start: (> time 4)
        actions: [ { stop: walk } ]
  assertions:
    - { condition: (= (event_count tick) 1), at: 1.5 }
    - { condition: (= (story_var visits) 1), at: 1.5 }
    - { condition: (= (event_count edge) 1), at: 5.0 }
    - { condition: (event_running walk), at: 3.0 }
    - { condition: (and (event_cancelled walk) (not (event_failed walk))), at: 4.5 }
    - { condition: (= (actor_speed visitor) 0), at: 5.0 }
    - { condition: (= (event_count tick) 3), at: 5.0 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 6.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
//! The log of a story played 4 s with these events, in this order, sorted:
//! the lines of one step come in the order of the file.
static std::vector<std::string>
sortedLog(std::vector<std::string> const& p_events)
{
    std::string body = R"(
  story:
    variables: { visits: 0 }
    events:
)";
    for (std::string const& event : p_events)
    {
        body += event;
    }
    robotik::Scenario const scenario = scenarioWith(body).take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 4.0);
    std::vector<std::string> log = simulation.mission().story()->log();
    robotik::RoboticCell const& cell = simulation.cell();
    for (char const* const actor : { "visitor", "child" })
    {
        robotik::Vector3 const at = cell.requirePose(actor).position;
        log.push_back(std::string(actor) + " " + std::to_string(at.x) + " " +
                      std::to_string(at.y));
    }
    std::ranges::sort(log);
    return log;
}

// -----------------------------------------------------------------------------
TEST(Story, TheOrderOfTheEventsDoesNotChangeTheRun)
{
    // Each event reads what another one changes: an end (after), a
    // variable, a pose (follow), a stop.
    std::vector<std::string> const events = {
        "      - { id: first,"
        " actions: [ { wait: 1 }, { add: { visits: 1 } } ] }\n",
        "      - { id: second, after: first, actions: [ { wait: 0.5 } ] }\n",
        "      - { id: counted, start: (> (story_var visits) 0),"
        " actions: [ { wait: 0.2 } ] }\n",
        "      - { id: walker, actor: visitor,"
        " actions: [ { walk_to: [0.0, 5.0] } ] }\n",
        "      - { id: follower, actor: child, actions: [ { follow:"
        " { target: visitor, distance: 1.0, until: (> time 3) } } ] }\n",
        "      - { id: stopper, start: (event_done second),"
        " actions: [ { stop: walker } ] }\n",
    };
    std::vector<std::string> reversed(events.rbegin(), events.rend());
    EXPECT_EQ(sortedLog(events), sortedLog(reversed));
}

// -----------------------------------------------------------------------------
TEST(Story, TwoStartsOnOneActorInOneStep)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    events:
      - id: polite
        actor: visitor
        start: (> time 1)
        actions: [ { wait: 1 } ]
      - id: urgent
        actor: visitor
        start: (> time 1)
        interrupt: true
        actions: [ { wait: 1 } ]
  assertions:
    # The interrupt takes the actor first; polite waits, it is not cancelled.
    - { condition: (and (event_running urgent) (not (event_started polite))), at: 1.5 }
    - { condition: (not (event_cancelled polite)), phase: always }
    - { condition: (event_running polite), at: 2.5 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 3.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, AnInterruptTakesItsActorAfterItsDelay)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    events:
      - id: walk
        actor: visitor
        actions: [ { walk_to: [0.0, 6.0] } ]
      - id: pause
        actor: visitor
        start: (> time 1)
        delay: 1
        interrupt: true
        actions: [ { wait: 0.5 } ]
  assertions:
    # During the delay, the visitor still walks.
    - { condition: (and (event_running walk) (event_running pause)), at: 1.5 }
    - { condition: (> (actor_speed visitor) 0), at: 1.5 }
    - { condition: (and (event_cancelled walk) (= (actor_speed visitor) 0)), at: 2.2 }
    - { condition: (event_done pause), at: 2.7 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 3.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, AnActorPlaysOneEventAtATime)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    events:
      - id: long
        actor: child
        actions: [ { wait: 3 } ]
      - id: polite
        actor: child
        start: (> time 1)
        actions: [ { wait: 0.5 } ]
      - id: rude
        actor: visitor
        actions: [ { wait: 3 } ]
      - id: urgent
        actor: visitor
        start: (> time 1)
        interrupt: true
        actions: [ { wait: 0.5 } ]
  assertions:
    # polite waits for long; urgent cancels rude: cancelled, not failed.
    - { condition: (and (event_running long) (not (event_running polite))), at: 2.0 }
    - { condition: (event_done polite), at: 3.6 }
    - { condition: (and (event_cancelled rude) (event_done urgent)), at: 2.0 }
    - { condition: (not (event_failed rude)), at: 2.0 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 4.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, StopWhenAndTimeoutEndAnEvent)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    events:
      - id: patient
        actions: [ { wait_until: { condition: (> time 100), timeout: 1 } } ]
      - id: wanderer
        actor: visitor
        stop_when: (> time 0.5)
        actions: [ { follow_path: { points: [[6, 3], [3, 3]], loop: true } } ]
      - id: follower
        actor: child
        actions: [ { follow: { target: visitor, distance: 1.0, until: (> time 3) } } ]
  assertions:
    # A timeout fails; a stop_when cancels.
    - { condition: (and (event_failed patient) (not (event_cancelled patient))), at: 1.5 }
    - { condition: (and (event_cancelled wanderer) (not (event_failed wanderer))), at: 1.0 }
    - { condition: (= (actor_speed visitor) 0), at: 1.0 }
    - { condition: (< (distance child visitor) 1.3), at: 2.9 }
    - { condition: (event_done follower), at: 3.2 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 3.5);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, InstantActionsChangeTheWorldAtOnce)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    variables: { checked_in: 0 }
    events:
      - id: instant
        actor: visitor
        actions:
          - teleport: { position: [1.0, 2.0, 0.0], rpy: [0, 0, 1.5708] }
          - expression: { name: smile, weight: 0.8 }
          - set: { checked_in: 1 }
          - hide: true
          - play: { clip: wave, duration: 1 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    simulation.step(robotik::Seconds(0.01));
    robotik::RoboticCell const& cell = simulation.cell();
    EXPECT_NEAR(cell.requirePose("visitor").position.x, 1.0, 1e-5);
    EXPECT_NEAR(cell.requirePose("visitor").position.y, 2.0, 1e-5);
    EXPECT_NEAR(cell.requirePose("visitor.head").position.z, 0.93 * 1.8, 1e-5);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(expression visitor smile)").value(),
        0.8);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(story_var checked_in)").value(),
        1.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(shown visitor)").value(), 0.0);
    EXPECT_DOUBLE_EQ(
        query(simulation, "(event_running instant)").value(),
        1.0)
        << "play lasts 1 s";
}

// -----------------------------------------------------------------------------
TEST(Story, TheSameSeedGivesTheSameStory)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    variables: { left: 0 }
    events:
      - id: drawn
        actor: visitor
        actions:
          - wait: [0.5, 2.0]
          - choose:
              - { actions: [ { set: { left: 1 } }, { walk_to: [6.0, 4.0] } ] }
              - { actions: [ { set: { left: 2 } }, { walk_to: [6.0, -4.0] } ] }
)")
                                           .take();
    auto runWith = [&](std::uint64_t p_seed)
    {
        auto opened =
            robotik::require(robotik::StandaloneSimulation::open(scenario));
        robotik::Simulation& simulation = opened.simulation();
        simulation.reset(robotik::Seed{ p_seed });
        runFor(simulation, 6.0);
        std::string trace = logOf(simulation);
        trace +=
            std::to_string(simulation.cell().requirePose("visitor").position.y);
        return trace;
    };
    EXPECT_EQ(runWith(4U), runWith(4U));
    bool differs = false;
    for (std::uint64_t seed = 5U; seed < 12U && !differs; ++seed)
    {
        differs = runWith(seed) != runWith(4U);
    }
    EXPECT_TRUE(differs) << "another seed draws another time or branch";
}

// -----------------------------------------------------------------------------
TEST(Story, AnEventAddedDoesNotChangeTheDrawsOfTheOthers)
{
    // The time drawn by 'drawn' is read from the log; 'extra' draws too, and
    // comes first in the file: with one stream for the story it would take
    // the first number of the seed.
    char const* const drawn = R"(
      - id: drawn
        actions: [ { wait: [0.5, 3.0] } ]
)";
    char const* const extra = R"(
      - id: extra
        actions: [ { wait: [0.5, 3.0] }, { wait: [0.5, 3.0] } ]
)";
    auto endOfDrawn = [&](std::string const& p_events)
    {
        robotik::Scenario const scenario =
            scenarioWith("  story:\n    events:" + p_events).take();
        auto opened =
            robotik::require(robotik::StandaloneSimulation::open(scenario));
        robotik::Simulation& simulation = opened.simulation();
        simulation.reset(robotik::Seed{ 7U });
        runFor(simulation, 4.0);
        for (std::string const& line :
             opened.simulation().mission().story()->log())
        {
            if (line.find("drawn: done") != std::string::npos)
            {
                return line;
            }
        }
        return std::string("drawn never ended");
    };
    EXPECT_EQ(endOfDrawn(drawn), endOfDrawn(std::string(extra) + drawn));
}

//! A scenario logic that adds the keyword 'ring': it rings for the time
//! written under it, then ends. It counts its steps and runs.
class RingLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* /*p_view*/) override
    {
        p_mission.addStoryAction(
            { .keyword = "ring",
              .needs_actor = true,
              .check = [](robotik::ConfigNode const& p_options)
                  -> robotik::Result<void>
              {
                  return p_options.asNumber()
                             ? robotik::success()
                             : robotik::failure("ring takes a time (s)");
              },
              .play =
                  [this](robotik::CustomStoryAction::Step const& p_step)
              {
                  ++steps;
                  if (p_step.first)
                  {
                      ++runs;
                      actor = p_step.actor;
                  }
                  return p_step.elapsed >=
                                 robotik::Seconds(*p_step.options.asNumber())
                             ? robotik::StoryOutcome::Done
                             : robotik::StoryOutcome::Busy;
              } });
        EXPECT_THROW(p_mission.addStoryAction(
                         { .keyword = "ring",
                           .play = [](auto const&) noexcept
                           { return robotik::StoryOutcome::Done; } }),
                     std::invalid_argument)
            << "a keyword is added once";
        EXPECT_THROW(p_mission.addStoryAction(
                         { .keyword = "walk_to",
                           .play = [](auto const&) noexcept
                           { return robotik::StoryOutcome::Done; } }),
                     std::invalid_argument)
            << "a built-in keyword stays built in";
    }

    int steps = 0;
    int runs = 0;
    std::string actor;
};

// -----------------------------------------------------------------------------
TEST(Story, AScenarioLogicAddsAnAction)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    events:
      - id: bell
        actor: visitor
        repeat: 2
        actions: [ { ring: 0.5 }, { wait: 0.1 } ]
  assertions:
    - { condition: (event_running bell), at: 0.3 }
    - { condition: (= (event_count bell) 2), at: 2.0 }
)")
                                           .take();
    RingLogic logic;
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario, &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 2.5);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    EXPECT_EQ(logic.runs, 2);
    EXPECT_EQ(logic.actor, "visitor");
    EXPECT_GE(logic.steps, 100) << "about 0.5 s of 0.01 s steps, twice";

    // Its errors are load errors that name the event and the action.
    RingLogic other;
    std::string const options = buildError(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { ring: loud } ] } ]
)",
                                           &other);
    EXPECT_NE(options.find("event 'a', action 1 (ring): ring takes a time"),
              std::string::npos)
        << options;
    RingLogic third;
    EXPECT_NE(buildError(R"(
  story:
    events: [ { id: a, actions: [ { ring: 1 } ] } ]
)",
                         &third)
                  .find("needs the 'actor:'"),
              std::string::npos);
    RingLogic fourth;
    std::string const unknown = buildError(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { rnig: 1 } ] } ]
)",
                                           &fourth);
    EXPECT_NE(unknown.find(", ring)"), std::string::npos)
        << "lists the added keywords: " << unknown;
}

//! Answers "hello" when its microphone hears "hi" from the visitor.
class AnswerLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context,
             robotik::Seconds /*p_dt*/) override
    {
        auto const* ear =
            p_context.robot.getSensors().findFirst<robotik::Microphone>();
        auto* voice =
            p_context.robot.getActuators().findFirst<robotik::Speaker>();
        ASSERT_NE(ear, nullptr);
        ASSERT_NE(voice, nullptr);
        heard_far = heard_far || ear->hasHeard("child", "far");
        if (!answered && ear->hasHeard("visitor", "hi"))
        {
            voice->say(
                "hello", "Hello, can I help you?", "visitor", p_context.time);
            answered = true;
            EXPECT_TRUE(voice->isSpeaking(p_context.time));
        }
    }

    bool answered = false;
    bool heard_far = false;
};

// -----------------------------------------------------------------------------
TEST(Story, TheRobotHearsAndAnswersThroughItsDevices)
{
    robotik::ScenarioSource source;
    source.scenario = robotik::ConfigNode::parse(R"(
scenario:
  id: story
  timeout: 10
  stop_when: (> time 4)
  perception: { fidelity: truth }   # the voice is named after a belief
  story:
    events:
      - id: greet
        actor: visitor
        actions: [ { say: { id: hi, text: Hi, to: robot } } ]
      - id: thanks
        actor: visitor
        start: (said robot hello)
        actions: [ { say: { id: thanks, text: Thanks } } ]
      - id: shout
        actor: child
        actions: [ { say: { id: far, text: "Too far" } } ]
  assertions:
    - { condition: (said robot hello), eventually: true }
    - { condition: (event_done thanks), eventually: true }
)")
                          .take();
    source.world = robotik::ConfigNode::parse(R"(
world:
  id: hall
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      sensors: { ear: { type: microphone, range: 4.0 } }
      actuators: { voice: { type: speaker } }
    - id: visitor
      type: actor
      pose: { position: [2.0, 0.0, 0.0] }
      actor: { height: 1.8 }
    - id: child
      type: actor
      pose: { position: [6.0, 2.0, 0.0] }
      actor: { height: 1.2 }
)")
                       .take();
    source.package = ".";
    auto read = robotik::readScenario(source, testAssets());
    ASSERT_TRUE(read) << read.error();
    robotik::Scenario const scenario = read.take();
    AnswerLogic logic;
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario, &logic));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 10.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    EXPECT_TRUE(logic.answered);
    EXPECT_FALSE(logic.heard_far)
        << "the child is 6.3 m away, the range is 4 m";
    // The robot does not hear itself; it hears a sentence when it ends.
    auto const* ear = simulation.mission()
                          .cell()
                          .robot()
                          .getSensors()
                          .findFirst<robotik::Microphone>();
    ASSERT_NE(ear, nullptr);
    EXPECT_FALSE(ear->hasHeard("robot", "hello"));
    EXPECT_TRUE(ear->hasHeard("visitor", "thanks"));
}

//! Asks the name of whoever says "hi", and keeps what the microphone gave.
class AskLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context,
             robotik::Seconds /*p_dt*/) override
    {
        auto const* ear =
            p_context.robot.getSensors().findFirst<robotik::Microphone>();
        auto* voice =
            p_context.robot.getActuators().findFirst<robotik::Speaker>();
        if (!asked && ear->hasHeard("visitor", "hi"))
        {
            robotik::Speaker::Sentence question;
            question.time = p_context.time;
            question.id = "ask_name";
            question.text = "Your name, please?";
            question.to = "visitor";
            question.asks = { "name" };
            voice->say(std::move(question));
            asked = true;
        }
        for (auto const& heard : ear->getHeard())
        {
            if (heard.id == "name" && heard.tells.contains("name"))
            {
                name = heard.tells.at("name");
            }
        }
    }

    bool asked = false;
    std::string name;
};

// -----------------------------------------------------------------------------
TEST(Story, ASentenceTellsAndAsksSlots)
{
    for (char const* const hearing : { "meaning", "text" })
    {
        SCOPED_TRACE(hearing);
        robotik::ScenarioSource source;
        source.scenario = robotik::ConfigNode::parse(std::string(R"(
scenario:
  id: story
  timeout: 10
  perception: { fidelity: truth }
  hearing: { fidelity: )") + hearing + R"( }
  story:
    events:
      - id: greet
        actor: visitor
        actions: [ { say: { id: hi, text: Hi, to: robot } } ]
      - id: answer
        actor: visitor
        start: (asked robot name)
        actions:
          - say: { id: name, text: "Alice Dupont.", to: robot,
                   tells: { name: Alice Dupont } }
  assertions:
    - { condition: (asked robot name), eventually: true }
    - { condition: (told visitor name), eventually: true }
    - { condition: (not (told visitor host)), phase: always }
    - { condition: (not (asked visitor name)), phase: always }
)")
                              .take();
        source.world = robotik::ConfigNode::parse(R"(
world:
  id: hall
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      sensors: { ear: { type: microphone, range: 4.0 } }
      actuators: { voice: { type: speaker } }
    - id: visitor
      type: actor
      pose: { position: [2.0, 0.0, 0.0] }
      actor: { height: 1.8 }
)")
                           .take();
        source.package = ".";
        robotik::Scenario const scenario =
            robotik::require(robotik::readScenario(source, testAssets()));
        AskLogic logic;
        auto opened = robotik::require(
            robotik::StandaloneSimulation::open(scenario, &logic));
        robotik::Simulation& simulation = opened.simulation();
        simulation.reset(robotik::Seed{ 1U });
        runFor(simulation, 10.0);
        EXPECT_TRUE(simulation.passed()) << logOf(simulation);
        EXPECT_TRUE(logic.asked);
        // The assertions know what was told; the robot gets it only with the
        // hearing "meaning" (a mock of understanding).
        EXPECT_EQ(logic.name,
                  std::string(hearing) == "meaning" ? "Alice Dupont" : "");
    }
}

// -----------------------------------------------------------------------------
TEST(Story, AWrongHearingOrTellsIsALoadError)
{
    robotik::ScenarioSource source;
    source.scenario = robotik::ConfigNode::parse(R"(
scenario:
  id: story
  hearing: { fidelity: understood }
)")
                          .take();
    source.world = robotik::ConfigNode::parse(R"(
world:
  id: hall
  entities:
    - { id: robot, type: robot, model: robotik.robots.generic.arm6.robot_6axis }
    - { id: visitor, type: actor, actor: { height: 1.8 } }
)")
                       .take();
    source.package = ".";
    auto read = robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read);
    EXPECT_NE(read.error().find("hearing.fidelity must be text or meaning"),
              std::string::npos)
        << read.error();
    source.scenario = robotik::ConfigNode::parse(R"(
scenario:
  id: story
  story:
    events:
      - id: greet
        actor: visitor
        actions: [ { say: { text: Hi, tells: { name: [Alice] } } } ]
)")
                          .take();
    read = robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read);
    EXPECT_NE(read.error().find("tells: the value of 'name' must be a text"),
              std::string::npos)
        << read.error();
}

// -----------------------------------------------------------------------------
TEST(Story, AFollowerWalksBesideItsTarget)
{
    // The visitor walks toward the robot (heading -x); the child keeps to
    // her right, which is +y.
    auto read = scenarioWith(R"(
  timeout: 10
  stop_when: (> time 7)
  story:
    places: { desk_front: [2.2, 0.0] }
    events:
      - id: arrive
        actor: visitor
        actions: [ { walk_to: desk_front } ]
      - id: hand
        actor: child
        actions:
          - follow: { target: visitor, distance: 0.6, beside: right, speed: 1.5 }
  assertions:
    - { condition: (and (> (distance child visitor) 0.45) (< (distance child visitor) 0.75)), at: 6.9 }
)");
    ASSERT_TRUE(read) << read.error();
    robotik::Scenario const scenario = read.take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 7.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    robotik::SimulatedMission const& mission = simulation.mission();
    double const child = mission.cell().requirePose("child").position.y;
    double const visitor = mission.cell().requirePose("visitor").position.y;
    EXPECT_NEAR(child - visitor, 0.6, 0.15) << "at her right, not behind her";

    // Errors.
    auto const bad = scenarioWith(R"(
  story:
    events: [ { id: a, actor: child, actions: [ { follow: { target: visitor, beside: up } } ] } ]
)");
    ASSERT_FALSE(bad);
    EXPECT_NE(bad.error().find("beside is left or right"), std::string::npos)
        << bad.error();
}

// -----------------------------------------------------------------------------
TEST(Story, AnActorWalksAndTalksAtTheSameTime)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    places: { up: [6.0, 3.0] }
    events:
      - id: greet
        actor: visitor
        actions:
          - parallel:
              - walk_to: up
              - say: { text: "Hello, I am on my way to the meeting room.", to: robot }
              - [ { wait: 0.5 }, { expression: smile } ]
      - id: waits
        actions:
          - parallel:
              - wait_until: { condition: (> time 100), timeout: 0.5 }
              - wait: 2
  assertions:
    # It speaks and walks at once; the say does not turn it to the robot.
    - { condition: (and (speaking visitor) (> (actor_speed visitor) 0)), at: 1.5 }
    - { condition: (< (heading_error visitor up) 0.01), at: 1.5 }
    - { condition: (> (expression visitor smile) 0), at: 1.0 }
    - { condition: (event_running greet), at: 1.5 }
    - { condition: (event_done greet), at: 5.0 }
    # One branch that fails fails the parallel, at once.
    - { condition: (event_failed waits), at: 1.0 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 5.5);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, ParallelBranchesDoNotShareAChannel)
{
    auto error = [](std::string const& p_story)
    {
        robotik::Result<robotik::Scenario> const read = scenarioWith(p_story);
        return read ? buildError(p_story) : read.error();
    };
    std::string const body = error(R"(
  story:
    events:
      - id: a
        actor: visitor
        actions: [ { parallel: [ { wait: 1 }, [ { wait: 1 }, { walk_to: robot } ], { turn_to: robot } ] } ]
)");
    EXPECT_NE(body.find("event 'a', action 1 (parallel): branches 2 and 3 both "
                        "use the body"),
              std::string::npos)
        << body;
    EXPECT_NE(error(R"(
  story:
    events:
      - id: a
        actor: visitor
        actions: [ { parallel: [ { say: hi }, { say: ho } ] } ]
)")
                  .find("both use the voice"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { parallel: [ { wait: 1 } ] } ] } ]
)")
                  .find("two branches at least"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actions: [ { parallel: [ { wait: 1 }, { say: hi } ] } ] } ]
)")
                  .find("needs the 'actor:'"),
              std::string::npos)
        << "a branch that voices needs the actor";
}

// -----------------------------------------------------------------------------
TEST(Story, ABehaviorIsWrittenOnceAndCalledByEvents)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    places: { counter: [1.6, 0.0] }
    behaviors:
      come:
        parameters: { at: counter, text: ~, speed: 1.2 }   # ~: needed
        actions:
          - walk_to: { target: "${at}", speed: "${speed}" }   # quoted in { }
          - say: { text: "${text}!", to: robot }
      come_and_go:
        parameters: [ text, back ]
        actions:
          - call: { behavior: come, args: { text: "${text}" } }
          - walk_to: ${back}
    events:
      - id: first
        actor: visitor
        actions:
          - call: { behavior: come, args: { text: Hello, at: [3.0, 1.0] } }
      - id: second
        actor: child
        actions:
          - call: { behavior: come_and_go, args: { text: Hi, back: [6.0, 2.0] } }
  assertions:
    - { condition: (event_done first), eventually: true }
    - { condition: (said child second_2), eventually: true }
)")
                                           .take();
    std::vector<robotik::StoryEvent> const& events =
        scenario.mission.story.events;
    ASSERT_EQ(events.size(), 2U);
    // The calls are gone: their actions are in the event, arguments in place.
    ASSERT_EQ(events[0].actions.size(), 2U);
    robotik::StoryAction const& walk = events[0].actions[0];
    ASSERT_TRUE(walk.targets.front().point.has_value())
        << "a whole argument keeps its shape";
    EXPECT_DOUBLE_EQ(walk.targets.front().point->x, 3.0);
    EXPECT_DOUBLE_EQ(walk.speed.value_or(robotik::LinearVelocity(0.0)).value(),
                     1.2)
        << "a default";
    EXPECT_EQ(events[0].actions[1].text, "Hello!")
        << "an argument inside a text";
    EXPECT_EQ(walk.where, "action 1 (call come), action 1 (walk_to)");
    ASSERT_EQ(events[1].actions.size(), 3U)
        << "a behavior may call another one";
    EXPECT_EQ(events[1].actions[0].targets.front().reference, "counter");
    EXPECT_EQ(events[1].actions[1].text, "Hi!");

    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 20.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
}

// -----------------------------------------------------------------------------
TEST(Story, AnActorAnswersWithWhatItKnowsForEachSlot)
{
    std::string const body = R"(
  story:
    actors:
      visitor:
        knows: { name: Alice Dupont, host: Ms Martin, greetings: [Hello, Good morning] }
    behaviors:
      answer:
        parameters: [ slot ]
        actions:
          - say: { id: "tell_${slot}", to: robot, text: "It is ${knows.${slot}}.",
                   tells: { "${slot}": "${knows.${slot}}" } }
    events:
      - id: hello
        actor: visitor
        actions:
          - say: { id: hello, text: { one_of: "${knows.greetings}" } }
      - id: "answer_${slot}"
        for_each: { slot: [name, host] }
        actor: visitor
        after: hello
        actions:
          - call: { behavior: answer, args: { slot: "${slot}" } }
  assertions:
    - { condition: (told visitor name), eventually: true }
    - { condition: (told visitor host), eventually: true }
    - { condition: (not (told visitor time)), phase: always }
    - { condition: (event_done answer_host), eventually: true }
)";
    robotik::Scenario const scenario = scenarioWith(body).take();
    std::vector<robotik::StoryEvent> const& events =
        scenario.mission.story.events;
    ASSERT_EQ(events.size(), 3U) << "one event per slot";
    EXPECT_EQ(events[1].id, "answer_name");
    EXPECT_EQ(events[2].id, "answer_host");
    robotik::StoryAction const& told = events[2].actions[0];
    EXPECT_EQ(told.text, "It is Ms Martin.");
    EXPECT_EQ(told.tells.at("host"), "Ms Martin");
    EXPECT_EQ(events[0].actions[0].texts.size(), 2U)
        << "a whole value keeps its shape: a list";

    // The sentence is drawn by the seed: same seed, same sentence.
    std::set<std::string> said;
    for (std::uint64_t seed = 1U; seed <= 12U; ++seed)
    {
        auto opened =
            robotik::require(robotik::StandaloneSimulation::open(scenario));
        robotik::Simulation& simulation = opened.simulation();
        simulation.reset(robotik::Seed{ seed });
        runFor(simulation, 12.0);
        EXPECT_TRUE(simulation.passed()) << logOf(simulation);
        std::string const first =
            simulation.mission().story()->utterances().front().text;
        said.insert(first);
        simulation.reset(robotik::Seed{ seed });
        runFor(simulation, 1.0);
        EXPECT_EQ(simulation.mission().story()->utterances().front().text,
                  first);
    }
    EXPECT_EQ(said, (std::set<std::string>{ "Hello", "Good morning" }));
}

// -----------------------------------------------------------------------------
TEST(Story, WhatAnActorDoesNotKnowIsALoadError)
{
    auto error = [](std::string const& p_body)
    {
        robotik::Result<robotik::Scenario> const read = scenarioWith(p_body);
        return read ? std::string() : read.error();
    };
    std::string const knows = R"(
  story:
    actors: { visitor: { knows: { name: Alice } } }
    events:
)";
    EXPECT_NE(error(knows + R"(
      - { id: a, actor: visitor, actions: [ { say: "${knows.age}" } ] }
)")
                  .find("the actor 'visitor' does not know 'age' (it knows: "
                        "name)"),
              std::string::npos);
    EXPECT_NE(error(knows + R"(
      - { id: a, actor: child, actions: [ { say: "${knows.name}" } ] }
)")
                  .find("the actor 'child' knows nothing"),
              std::string::npos);
    EXPECT_NE(error(knows + R"y(
      - { id: a, actions: [ { wait_until: "(said ${knows.name} hi)" } ] }
)y")
                  .find("is in an event without actor"),
              std::string::npos);
    EXPECT_NE(error(knows + R"(
      - { id: a, for_each: { n: [1, 2] }, actor: visitor, actions: [ { wait: "${n}" } ] }
)")
                  .find("two events have the id 'a' (with for_each, put "
                        "${name} in the id)"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events:
      - { id: a, actor: visitor, actions: [ { say: { text: { one_of: [] } } } ] }
)")
                  .find("text: one_of takes a list of texts"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Story, ACallThatDoesNotFitIsALoadError)
{
    auto error = [](std::string const& p_actions)
    {
        robotik::Result<robotik::Scenario> const read = scenarioWith(R"(
  story:
    behaviors:
      hello: { parameters: [ who ], actions: [ { say: "Hello ${who}" } ] }
      ping: { actions: [ { call: pong } ] }
      pong: { actions: [ { call: ping } ] }
    events: [ { id: a, actor: visitor, actions: [ )" + p_actions + R"( ] } ]
)");
        return read ? std::string() : read.error();
    };
    EXPECT_NE(error("{ call: bye }")
                  .find("event 'a', action 1 (call bye): no behavior 'bye' "
                        "(known: hello, ping, pong)"),
              std::string::npos)
        << error("{ call: bye }");
    EXPECT_NE(error("{ call: hello }").find("needs the argument 'who'"),
              std::string::npos);
    EXPECT_NE(
        error("{ call: { behavior: hello, args: { who: Bob, how: loud } } }")
            .find("has no parameter 'how'"),
        std::string::npos);
    EXPECT_NE(error("{ call: { behavior: hello, args: { who: [1, 2] } } }")
                  .find("is inside a text"),
              std::string::npos);
    EXPECT_NE(error("{ call: ping }")
                  .find("a behavior that calls itself (ping -> pong -> ping)"),
              std::string::npos)
        << error("{ call: ping }");
    // An error inside the behavior names the call and the action.
    robotik::Result<robotik::Scenario> const inside = scenarioWith(R"(
  story:
    behaviors:
      lost: { actions: [ { wait: 1 }, { walk_to: "${where}" } ] }
    events: [ { id: a, actor: visitor, actions: [ { call: lost } ] } ]
)");
    ASSERT_FALSE(inside);
    EXPECT_NE(inside.error().find("'${where}' is no parameter of the behavior"),
              std::string::npos)
        << inside.error();
}

// -----------------------------------------------------------------------------
//! A package folder with this story file and this scenario, read from disk.
static robotik::Result<robotik::Scenario>
withImport(std::string const& p_shared, std::string const& p_story)
{
    std::filesystem::path const root =
        std::filesystem::path(testing::TempDir()) / "robotik_story_import";
    std::filesystem::create_directories(root / "scenarios");
    std::ofstream(root / "scenarios/hall.story.yaml") << p_shared;
    std::ofstream(root / "scenarios/notes.yaml") << "story: {}\n";
    robotik::ScenarioSource source;
    source.scenario =
        robotik::ConfigNode::parse("scenario:\n  id: story\n" + p_story).take();
    source.world = robotik::ConfigNode::parse(HALL).take();
    source.package = root;
    return robotik::readScenario(source, testAssets());
}

// -----------------------------------------------------------------------------
TEST(Story, AStoryImportsPlacesAndBehaviorsFromAFile)
{
    char const* const shared = R"(
story:
  places: { counter: [1.6, 0.0] }
  variables: { greeted: 0 }
  behaviors:
    greet:
      parameters: [ text ]
      actions: [ { walk_to: counter }, { say: "${text}" }, { add: { greeted: 1 } } ]
)";
    robotik::Scenario const scenario = withImport(shared, R"(
  story:
    imports: [ scenarios/hall.story.yaml ]
    events:
      - { id: a, actor: visitor, actions: [ { call: { behavior: greet, args: { text: Hi } } } ] }
  assertions:
    - { condition: (= (story_var greeted) 1), eventually: true }
)")
                                           .take();
    EXPECT_TRUE(scenario.mission.story.places.contains("counter"));
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 10.0);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);

    robotik::Result<robotik::Scenario> const twice = withImport(shared, R"(
  story:
    imports: [ scenarios/hall.story.yaml ]
    places: { counter: [0.0, 0.0] }
)");
    ASSERT_FALSE(twice);
    EXPECT_NE(twice.error().find("place 'counter' is given twice"),
              std::string::npos)
        << twice.error();
    robotik::Result<robotik::Scenario> const role = withImport(shared, R"(
  story:
    imports: [ scenarios/notes.yaml ]
)");
    ASSERT_FALSE(role);
    EXPECT_NE(role.error().find("is not a x.story.yaml file"),
              std::string::npos)
        << role.error();
}

// -----------------------------------------------------------------------------
TEST(Story, ARaceEndsWithItsFirstBranch)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    variables: { welcomed: 0, ignored: 0, first: 0, second: 0 }
    behaviors:
      impatient:
        parameters: [ welcome, words ]
        actions:
          - race:
              - wait_until: (> (story_var ${welcome}) 0)
              - [ { wait: 1.0 }, { say: { id: "${words}", text: "Is anybody here?" } }, { walk_to: [6.0, 4.0] } ]
    events:
      - { id: welcome, start: (> time 0.5), actions: [ { set: { welcomed: 1 } } ] }
      # Welcomed at 0.5 s: the first branch wins, the visitor never speaks.
      - { id: visitor_waits, actor: visitor,
          actions: [ { call: { behavior: impatient, args: { welcome: welcomed, words: anybody } } } ] }
      # Nobody welcomes the child: it speaks, walks away, and the race ends there.
      - { id: child_waits, actor: child,
          actions: [ { call: { behavior: impatient, args: { welcome: ignored, words: hello } } } ] }
      # A branch that fails ends the race as failed.
      - id: gives_up
        actions:
          - race:
              - wait_until: { condition: (> time 100), timeout: 0.3 }
              - wait: 2
      # Both branches end in the first step: the first in the list wins.
      - { id: tie, actions: [ { race: [ { set: { first: 1 } }, { set: { second: 1 } } ] } ] }
  assertions:
    - { condition: (event_done visitor_waits), at: 0.6 }
    - { condition: (not (said visitor anybody)), at: 3.0 }
    - { condition: (said child hello), at: 1.5 }
    # It speaks from 1.0 s to 2.6 s, then walks 2 m at 0.9 m/s.
    - { condition: (and (event_running child_waits) (> (actor_speed child) 0)), at: 3.5 }
    - { condition: (event_done child_waits), at: 6.0 }
    - { condition: (event_failed gives_up), at: 0.5 }
    - { condition: (and (= (story_var first) 1) (= (story_var second) 0)), at: 0.1 }
)")
                                           .take();
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(scenario));
    robotik::Simulation& simulation = opened.simulation();
    simulation.reset(robotik::Seed{ 1U });
    runFor(simulation, 6.5);
    EXPECT_TRUE(simulation.passed()) << logOf(simulation);
    EXPECT_NE(logOf(simulation).find("visitor_waits: race won by branch 1"),
              std::string::npos);
    EXPECT_NE(logOf(simulation).find("gives_up: race won by branch 1 (failed)"),
              std::string::npos);

    auto error = [](std::string const& p_story)
    {
        robotik::Result<robotik::Scenario> const read = scenarioWith(p_story);
        return read ? buildError(p_story) : read.error();
    };
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { race: [ { wait: 1 } ] } ] } ]
)")
                  .find("race takes a list of two branches at least"),
              std::string::npos);
    EXPECT_NE(error(R"(
  story:
    events: [ { id: a, actor: visitor, actions: [ { race: [ { walk_to: robot }, { turn_to: robot } ] } ] } ]
)")
                  .find("both use the body"),
              std::string::npos);
}

//! A world where the actors are points and nothing is drawn: a story plays
//! on it without a mission, as in a bridge to another simulator.
class PointWorld final: public robotik::StoryWorld
{
public:

    // -----------------------------------------------------------------------------
    robotik::Seconds getTime() const override
    {
        return time;
    }

    // -----------------------------------------------------------------------------
    robotik::Metrics getMetrics() const override
    {
        robotik::Metrics metrics;
        metrics.set("time", time.value());
        return metrics;
    }

    // -----------------------------------------------------------------------------
    robotik::Pose requirePose(std::string_view p_id) const override
    {
        auto const found = poses.find(p_id);
        if (found == poses.end())
        {
            throw std::invalid_argument("no entity '" + std::string(p_id) +
                                        "'");
        }
        return found->second;
    }

    // -----------------------------------------------------------------------------
    void placeActor(std::string_view p_id,
                    robotik::Vector3 const& p_at,
                    robotik::Radians p_heading) override
    {
        poses[std::string(p_id)] =
            robotik::Pose{ p_at,
                           robotik::Quaternion::fromAngleAxis(
                               p_heading, robotik::Vector3(0.0, 0.0, 1.0)) };
    }

    // -----------------------------------------------------------------------------
    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    robotik::Length /*p_above*/) override
    {
        if (!p_text.empty())
        {
            speeches.push_back(std::string(p_id) + ": " + p_text);
        }
    }

    robotik::Seconds time{ 0.0 };
    std::map<std::string, robotik::Pose, std::less<>> poses;
    std::vector<std::string> speeches;
};

// -----------------------------------------------------------------------------
TEST(Story, PlaysOnAWorldWithoutMission)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    places: { counter: [1.6, 0.0] }
    events:
      - id: arrive
        actor: visitor
        start: (> time 1)
        actions:
          - walk_to: counter
          - say: { id: hello, text: "Hello, I have a meeting.", to: robot }
)")
                                           .take();
    robotik::ConditionVocabulary const vocabulary{ { "time" }, {} };
    std::vector<robotik::CustomStoryAction> const none;
    robotik::Story story(
        scenario.mission.story,
        scenario.cell,
        [&vocabulary](std::string_view p_text)
        { return robotik::compileCondition(p_text, vocabulary); },
        none);

    PointWorld world;
    world.poses["robot"] = robotik::Pose{};
    world.placeActor(
        "visitor", robotik::Vector3(6.0, 0.0, 0.0), robotik::Radians(3.14159));
    world.placeActor(
        "child", robotik::Vector3(6.0, 2.0, 0.0), robotik::Radians(0.0));
    story.reset(world, robotik::Seed{ 1U });

    robotik::Seconds const dt(0.01);
    while (world.time < robotik::Seconds(0.9))
    {
        world.time += dt;
        story.step(world, dt);
    }
    // Before its start condition, the visitor waits at the door.
    EXPECT_EQ(story.requireStarts("arrive"), 0U);
    EXPECT_DOUBLE_EQ(world.requirePose("visitor").position.x, 6.0);

    while (world.time < robotik::Seconds(10.0))
    {
        world.time += dt;
        story.step(world, dt);
    }
    robotik::Vector3 const at = world.requirePose("visitor").position;
    EXPECT_NEAR(at.x, 1.6, 0.11);
    EXPECT_NEAR(at.y, 0.0, 0.11);
    EXPECT_EQ(story.requireCompletions("arrive"), 1U);
    EXPECT_TRUE(story.said("visitor", "hello"));
    EXPECT_EQ(world.speeches,
              std::vector<std::string>{ "visitor: Hello, I have a meeting." });
    // The story moves its actors only.
    EXPECT_DOUBLE_EQ(world.requirePose("robot").position.x, 0.0);
    EXPECT_DOUBLE_EQ(world.requirePose("child").position.x, 6.0);
}

// -----------------------------------------------------------------------------
TEST(Story, APlaceFollowsItsEntity)
{
    robotik::Scenario const scenario = scenarioWith(R"(
  story:
    places:
      in_front_of_robot: { of: robot, at: [1.0, 0.0] }
    events:
      - { id: come, actor: visitor, actions: [ { walk_to: in_front_of_robot } ] }
)")
                                           .take();
    robotik::ConditionVocabulary const vocabulary{ { "time" }, {} };
    std::vector<robotik::CustomStoryAction> const none;
    robotik::Story story(
        scenario.mission.story,
        scenario.cell,
        [&vocabulary](std::string_view p_text)
        { return robotik::compileCondition(p_text, vocabulary); },
        none);

    // The robot at (2, 2) faces +Y: the place is 1 m in front of it, at (2, 3).
    PointWorld world;
    world.poses["robot"] = robotik::Pose{
        robotik::Vector3(2.0, 2.0, 0.0),
        robotik::Quaternion::fromAngleAxis(robotik::Radians(1.5707963),
                                           robotik::Vector3(0.0, 0.0, 1.0))
    };
    world.placeActor(
        "visitor", robotik::Vector3(6.0, 0.0, 0.0), robotik::Radians(3.14159));
    world.placeActor(
        "child", robotik::Vector3(6.0, 2.0, 0.0), robotik::Radians(0.0));
    story.reset(world, robotik::Seed{ 1U });
    robotik::Vector3 const place =
        story.requirePlace(world, "in_front_of_robot");
    EXPECT_NEAR(place.x, 2.0, 1e-6);
    EXPECT_NEAR(place.y, 3.0, 1e-6);

    robotik::Seconds const dt(0.01);
    while (world.time < robotik::Seconds(10.0))
    {
        world.time += dt;
        story.step(world, dt);
    }
    EXPECT_EQ(story.requireCompletions("come"), 1U);
    robotik::Vector3 const at = world.requirePose("visitor").position;
    EXPECT_NEAR(at.x, 2.0, 0.11);
    EXPECT_NEAR(at.y, 3.0, 0.11);

    // A place must follow an entity of the world.
    robotik::Result<robotik::Scenario> const lost = scenarioWith(R"(
  story:
    places: { lost: { of: nobody, at: [1.0, 0.0] } }
)");
    ASSERT_FALSE(lost);
    EXPECT_NE(lost.error().find("'of: nobody' is no entity of the world"),
              std::string::npos);
}
