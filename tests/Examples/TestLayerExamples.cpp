// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The smallest program of each layer, kept here so that it always builds and
// runs. The Robot layer one is OpenRobot.MovesAJointInAFewLines
// (tests/Robot/TestOpenRobotScene.cpp). doc/tutorials/02-four-small-programs.md shows them.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "PickPlaceScenario.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include "Compages/World/World.hpp"

// -----------------------------------------------------------------------------
//! Describe a robot and a cube in a few lines of text. Run one skill until it ends, without custom scenario logic.
TEST(LayerExamples, TaskRunsOneSkill)
{
    auto opened = robotik::require(
        robotik::Simulation::openWorld(robotik::require(robotik::parseWorld(R"(
            entities:
              - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
              - id: cube
                type: prop
                shape: { type: box, size: [0.04, 0.04, 0.04] }
                pose: { position: [0.4, 0.2, 0.02] }
        )"))));
    robotik::Simulation& simulation = *opened;
    auto const raise =
        simulation.mission().skills().add<robotik::MoveJointSkill>(
            { .name = "Raise" }, "joint2", robotik::Radians(0.5));
    EXPECT_EQ(robotik::run(simulation, raise, robotik::Seconds(10.0)),
              robotik::SkillState::Succeeded);

    robotik::JointSet const& joints = simulation.cell().robot().joints();
    EXPECT_NEAR(joints.position(joints.requireRevolute("joint2")).value(),
                0.5,
                0.02);
    EXPECT_NEAR(simulation.cell().requirePose("cube").position.x,
                0.4,
                1e-6); // truth, for a measure
}

// -----------------------------------------------------------------------------
//! A robot opened by its name is complete: it can be stopped, and two skills
//! never move the same joint together. True for a robot of a pack (its arm is
//! named) and for a model alone (one group of all its joints).
TEST(LayerExamples, ARobotOpenedByNameIsComplete)
{
    for (std::string const name : { "robotik.robots.generic.arm6.arm_6axis",
                                    "robotik.robots.generic.arm6.robot_6axis" })
    {
        SCOPED_TRACE(name);
        auto opened = robotik::require(robotik::Simulation::openRobot(name));
        auto& simulation = *opened;
        auto& skills = simulation.mission().skills();
        for (char const* const standard : { "Home", "Stop", "EmergencyStop" })
        {
            EXPECT_NE(skills.find(standard), robotik::NO_SKILL) << standard;
        }

        // No resource is written: each skill says which joint it moves.
        auto const up = skills.add<robotik::MoveJointSkill>(
            { .name = "Up" }, "joint2", robotik::Radians(0.5));
        auto const down = skills.add<robotik::MoveJointSkill>(
            { .name = "Down" }, "joint2", robotik::Radians(0.1));
        ASSERT_EQ(skills.description(up).resources.size(), 1U);
        skills.request(up);
        skills.request(down);
        robotik::run(simulation, robotik::Seconds(0.1));
        EXPECT_EQ(skills.state(up), robotik::SkillState::Running);
        EXPECT_EQ(skills.state(down), robotik::SkillState::Waiting);
    }
    EXPECT_FALSE(robotik::Simulation::openRobot("robotik.no.such_robot"));
}

// -----------------------------------------------------------------------------
//! The pick-and-place world without its controller, and its scenario logic: the
//! skills and the observers of the planner (PickPlacePlanning.cpp).
static robotik::Result<std::unique_ptr<robotik::Simulation>>
pickAndPlace(PickPlaceScenario& p_logic)
{
    auto scenario = robotik::loadScenario(
        repoFile(
            "demos/PickAndPlace/scenarios/pick_and_place_pddl.scenario.yaml"),
        testAssets());
    if (!scenario)
    {
        return robotik::failure(scenario.error());
    }
    robotik::Scenario loaded = scenario.take();
    loaded.mission.role = {}; // The program gives the goals.
    return robotik::Simulation::open(std::move(loaded), &p_logic);
}

// -----------------------------------------------------------------------------
//! Task layer, a goal without a sequence of skills: the planner finds detect,
//! pick and place in the PDDL domain, the cell runs them.
TEST(LayerExamples, TaskReachesAGoal)
{
    PickPlaceScenario logic;
    auto opened = pickAndPlace(logic);
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();

    robotik::GoalId const goal =
        simulation.mission().submit("(in red_cube box)").take();
    EXPECT_EQ(robotik::run(simulation, robotik::Seconds(60.0)),
              robotik::Status::SUCCESS);
    EXPECT_EQ(simulation.mission().goalState(goal),
              robotik::GoalState::Reached);
    EXPECT_EQ(simulation.requireQuery("inside", { "red_cube", "box" }), 1.0);
}

// -----------------------------------------------------------------------------
//! A goal that names nothing in the domain is refused before any step.
TEST(LayerExamples, SubmitRefusesAGoalTheDomainDoesNotKnow)
{
    PickPlaceScenario logic;
    auto opened = pickAndPlace(logic);
    ASSERT_TRUE(opened) << opened.error();
    EXPECT_FALSE(opened.value()->mission().submit("(flying red_cube)"));
}

//! What the hello scenario needs from C++: count the steps, stop after 2 s.
class HelloLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void reset(robotik::Simulation& /*p_mission*/,
               robotik::Seed /*p_seed*/) override
    {
        m_ticks = 0;
    }

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& /*p_context*/,
             robotik::Seconds /*p_dt*/) override
    {
        ++m_ticks;
    }

    // -----------------------------------------------------------------------------
    void measure(robotik::Simulation const& /*p_mission*/,
                 robotik::Metrics& p_metrics) const override
    {
        p_metrics.set("hello.ticks", static_cast<double>(m_ticks));
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override
    {
        return p_context.time >= robotik::Seconds(2.0)
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

private:

    int m_ticks = 0;
};

// ----------------------------------------------------------------------------
//! Package layer: a scenario file builds the cell and judges the run.
TEST(LayerExamples, PackageScenarioFile)
{
    robotik::Scenario scenario = robotik::require(robotik::loadScenario(
        repoFile("doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml"),
        testAssets()));

    HelloLogic logic;
    auto opened = robotik::require(
        robotik::Simulation::open(std::move(scenario), &logic));
    EXPECT_TRUE(opened->run(robotik::Seconds(10.0)));
    EXPECT_EQ(opened->outcome(),
              robotik::Simulation::Outcome::ControllerSucceeded);
}
