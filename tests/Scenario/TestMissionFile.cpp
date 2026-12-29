// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The mission: section of a scenario and the x.mission.yaml files.

#include "main.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include <filesystem>
#include <fstream>
#include <string>

static char const* const ROOM = R"(
world:
  id: room
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
)";

static char const* const CAFE = R"(
mission:
  role: You are a waiter.
  serve: (on ?cup ?place)
  rest: [ (at station) ]
  patience: 12
  planning: { domain: scenarios/cafe.domain.pddl, latency: 0.4, background: true }
)";

// -----------------------------------------------------------------------------
//! Reads a scenario with this body, in a package that holds a mission file.
static robotik::Result<robotik::Scenario> read(std::string const& p_body)
{
    std::filesystem::path const root =
        std::filesystem::path(testing::TempDir()) / "robotik_mission_file";
    std::filesystem::create_directories(root / "scenarios");
    std::ofstream(root / "scenarios/cafe.mission.yaml") << CAFE;
    std::ofstream(root / "scenarios/cafe.domain.pddl")
        << "(define (domain cafe))";
    robotik::ScenarioSource source;
    source.scenario =
        robotik::ConfigNode::parse("scenario:\n  id: cafe\n" + p_body).take();
    source.world = robotik::ConfigNode::parse(ROOM).take();
    source.package = root;
    return robotik::readScenario(source, testAssets());
}

// -----------------------------------------------------------------------------
TEST(MissionFile, ReadsTheRoleFromItsFile)
{
    auto scenario = read("  mission: scenarios/cafe.mission.yaml\n"
                         "  dialog: { user: [ Hello ] }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    robotik::MissionSpec const& spec = scenario.value().mission;
    ASSERT_EQ(spec.role.serve.size(), 1U) << "a literal alone is a list of one";
    EXPECT_EQ(robotik::toString(spec.role.serve[0]), "(on ?cup ?place)");
    EXPECT_EQ(robotik::toString(spec.role.rest.at(0)), "(at station)");
    EXPECT_DOUBLE_EQ(spec.role.patience.value(), 12.0);
    EXPECT_TRUE(robotik::hasGoals(spec));
    EXPECT_EQ(spec.knowledge.domain.filename(), "cafe.domain.pddl");
    EXPECT_DOUBLE_EQ(spec.planner.latency.value(), 0.4);
    EXPECT_TRUE(spec.planner.background);
    EXPECT_TRUE(robotik::isEmpty(spec.role.goals));
    // What a role changes in the dialog, unless the dialog says otherwise.
    ASSERT_TRUE(spec.dialog);
    EXPECT_EQ(spec.dialog->system, "You are a waiter.");
    EXPECT_EQ(spec.dialog->on_busy, robotik::DialogSpec::OnBusy::Queue);
    EXPECT_TRUE(spec.dialog->narrate);

    scenario = read("  mission: scenarios/cafe.mission.yaml\n"
                    "  dialog: { on_busy: refuse, narrate: false }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    EXPECT_EQ(scenario.value().mission.dialog->on_busy,
              robotik::DialogSpec::OnBusy::Refuse);
    EXPECT_FALSE(scenario.value().mission.dialog->narrate);

    // Written in the scenario, without anybody to talk to.
    scenario = read("  mission:\n"
                    "    goals: [ (on tea table1) ]\n"
                    "    planning: { domain: scenarios/cafe.domain.pddl }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    EXPECT_FALSE(scenario.value().mission.dialog);
    EXPECT_EQ(scenario.value().mission.role.goals.literals.size(), 1U);
}

// -----------------------------------------------------------------------------
TEST(MissionFile, AGoalMayLeaveTheChoiceOfAnObject)
{
    auto const goals = [](std::string const& p_goals)
    {
        auto const scenario =
            read("  mission:\n"
                 "    goals: " +
                 p_goals +
                 "\n"
                 "    planning: { domain: scenarios/cafe.domain.pddl }\n");
        return scenario ? robotik::toPddl(scenario.value().mission.role.goals)
                        : scenario.error();
    };
    EXPECT_EQ(goals("(on tea table1)"), "(on tea table1)");
    EXPECT_EQ(goals("[ (on tea table1), (not (at station)) ]"),
              "(and (on tea table1) (not (at station)))");
    EXPECT_EQ(goals("(exists (?c - cup) (on ?c table1))"),
              "(exists (?c - cup) (on ?c table1))");
    EXPECT_NE(goals("(forall (?c - cup) (on ?c table1))").find(":derived"),
              std::string::npos);

    // The older key says what replaces it.
    auto const older = read("  controller: { planner: { domain: "
                            "scenarios/cafe.domain.pddl, "
                            "goal_pddl: \"(at station)\" } }\n");
    ASSERT_FALSE(older);
    EXPECT_NE(older.error().find("goal_pddl is now goal"), std::string::npos)
        << older.error();
}

// -----------------------------------------------------------------------------
TEST(MissionFile, ReadsWhatTheRobotKeeps)
{
    auto const scenario =
        read("  mission:\n"
             "    keep: (on ?cup table1)\n"
             "    retry: 5\n"
             "    planning: { domain: scenarios/cafe.domain.pddl }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    robotik::RoleSpec const& role = scenario.value().mission.role;
    ASSERT_EQ(role.keep.size(), 1U);
    EXPECT_EQ(robotik::toString(role.keep[0]), "(on ?cup table1)");
    EXPECT_DOUBLE_EQ(role.retry.value(), 5.0);
}

// -----------------------------------------------------------------------------
TEST(MissionFile, ReadsTheArgumentsOfATree)
{
    auto scenario = read("  controller:\n"
                         "    behavior_tree: scenarios/cafe.domain.pddl\n"
                         "    arguments: { cup: tea }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    EXPECT_EQ(scenario.value().mission.controller.arguments.at("cup"), "tea");
    scenario = read("  controller: { arguments: { cup: tea } }\n");
    ASSERT_FALSE(scenario);
    EXPECT_NE(scenario.error().find("behavior_tree"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(MissionFile, TheKnowledgeStandsBesideTheGoals)
{
    // The short form: no planning: section when nothing is tuned.
    auto scenario = read("  mission:\n"
                         "    domain: scenarios/cafe.domain.pddl\n"
                         "    facts: [ (told tea bar) ]\n"
                         "    goals: (on tea table1)\n");
    ASSERT_TRUE(scenario) << scenario.error();
    robotik::MissionSpec const& spec = scenario.value().mission;
    EXPECT_EQ(spec.knowledge.domain.filename(), "cafe.domain.pddl");
    EXPECT_EQ(spec.knowledge.facts.size(), 1U);
    EXPECT_EQ(robotik::toString(spec.role.goals), "(on tea table1)");

    // Twice the domain: which one?
    scenario = read("  mission:\n"
                    "    domain: scenarios/cafe.domain.pddl\n"
                    "    goals: (on tea table1)\n"
                    "    planning: { domain: scenarios/cafe.domain.pddl }\n");
    ASSERT_FALSE(scenario);
    EXPECT_NE(scenario.error().find("domain"), std::string::npos);

    // A behavior tree may know things too.
    scenario = read("  controller:\n"
                    "    behavior_tree: scenarios/cafe.domain.pddl\n"
                    "    knowledge: { domain: scenarios/cafe.domain.pddl }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    EXPECT_FALSE(robotik::hasGoals(scenario.value().mission));
    EXPECT_FALSE(scenario.value().mission.knowledge.domain.empty());

    // controller.planner: the short form of a mission with one goal.
    scenario = read("  controller:\n"
                    "    planner: { domain: scenarios/cafe.domain.pddl,\n"
                    "               goal: [ (at station) ] }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    EXPECT_TRUE(robotik::hasGoals(scenario.value().mission));
    EXPECT_EQ(robotik::toString(scenario.value().mission.role.goals),
              "(at station)");
}

// -----------------------------------------------------------------------------
TEST(MissionFile, ReadsTheRecipes)
{
    std::string const head =
        "  mission:\n"
        "    rest: (at station)\n"
        "    planning: { domain: scenarios/cafe.domain.pddl }\n"
        "    recipes:\n";
    auto scenario = read(
        head +
        "      - achieves: (on ?cup table1)\n"
        "        when: [ (at station), (not (holding ?cup)) ]\n"
        "        behavior_tree: scenarios/cafe.domain.pddl\n"
        "        timeout: 20\n"
        "      - achieves: (ready)\n"
        "        exclusive: true\n"
        "        grafcet: { file: scenarios/cafe.domain.pddl, success: X2 }\n");
    ASSERT_TRUE(scenario) << scenario.error();
    std::vector<robotik::Recipe> const& recipes =
        scenario.value().mission.role.recipes;
    ASSERT_EQ(recipes.size(), 2U);
    EXPECT_EQ(robotik::toString(recipes[0].achieves), "(on ?cup table1)");
    EXPECT_EQ(robotik::toString(recipes[0].when.at(1)), "(not (holding ?cup))");
    EXPECT_DOUBLE_EQ(recipes[0].timeout.value(), 20.0);
    EXPECT_FALSE(recipes[0].exclusive);
    EXPECT_FALSE(recipes[0].grafcet);
    EXPECT_TRUE(recipes[1].exclusive);
    ASSERT_TRUE(recipes[1].grafcet);
    EXPECT_EQ(recipes[1].grafcet->success, "X2");

    auto error = [&](std::string const& p_recipe)
    {
        auto const wrong = read(head + "      - { " + p_recipe + " }\n");
        return wrong ? std::string() : wrong.error();
    };
    EXPECT_NE(error("achieves: (ready)").find("behavior_tree or a grafcet"),
              std::string::npos);
    EXPECT_NE(
        error("behavior_tree: scenarios/cafe.domain.pddl").find("one literal"),
        std::string::npos);
    EXPECT_NE(error("achieves: (ready), cost: 3").find("cost"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(MissionFile, MistakesAreLoadErrors)
{
    auto error = [](std::string const& p_body)
    {
        auto const scenario = read(p_body);
        return scenario ? std::string() : scenario.error();
    };
    std::string const planning =
        "planning: { domain: scenarios/cafe.domain.pddl }";
    EXPECT_NE(
        error("  mission: scenarios/cafe.domain.pddl\n").find("x.mission.yaml"),
        std::string::npos);
    EXPECT_NE(
        error("  mission: { rest: (at station) }\n").find("mission.domain"),
        std::string::npos);
    EXPECT_NE(error("  mission: { serve: (on ?c ?p), " + planning + " }\n")
                  .find("nothing to do"),
              std::string::npos);
    EXPECT_NE(
        error("  mission: { steps: [ go ], " + planning + " }\n").find("steps"),
        std::string::npos);
    EXPECT_NE(error("  mission: { rest: (at station), domain: "
                    "scenarios/cafe.domain.pddl, planning: { facts: [ (at bar) "
                    "] } }\n")
                  .find("not in planning"),
              std::string::npos)
        << "facts left in the older place are never ignored";
    EXPECT_NE(error("  mission: { rest: at(station), " + planning + " }\n")
                  .find("mission: rest"),
              std::string::npos);
    EXPECT_NE(error("  mission: { rest: (at station), planning: { domain: "
                    "scenarios/cafe.domain.pddl, goal: [ (at station) ] } }\n")
                  .find("takes no goal"),
              std::string::npos);
    EXPECT_NE(error("  mission: scenarios/cafe.mission.yaml\n"
                    "  controller: { planner: { domain: "
                    "scenarios/cafe.domain.pddl } }\n"
                    "  dialog: { narrate: true }\n")
                  .find("controller.planner"),
              std::string::npos);
    EXPECT_NE(error("  mission: scenarios/cafe.mission.yaml\n"
                    "  dialog: { system: You are a cook. }\n")
                  .find("dialog.system"),
              std::string::npos);
    EXPECT_NE(
        error("  controller: { planner: { domain: scenarios/cafe.domain.pddl, "
              "goal: [ (at station) ], latency: -1 } }\n")
            .find("latency"),
        std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Demos, EveryScenarioIsReadable)
{
    // The CI does not play the slow demos: at least, their files have no key
    // that the readers do not know and no list in the wrong place.
    int count = 0;
    for (auto const& entry :
         std::filesystem::recursive_directory_iterator(repoFile("demos")))
    {
        if (!entry.path().string().ends_with(".scenario.yaml"))
        {
            continue;
        }
        auto const scenario = robotik::loadScenario(entry.path(), testAssets());
        // The models of two demos are downloaded when they are built.
        std::string const error = scenario ? "" : scenario.error();
        EXPECT_TRUE(scenario ||
                    error.find("No asset pack") != std::string::npos)
            << error;
        ++count;
    }
    EXPECT_GT(count, 40);
}
