// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot with a role: nobody writes its steps. A small shop without physics
// nor simulator: the skills change the shop at once, the observers read what
// the robot knows of it.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

using namespace robotik::literals;

static char const* const SHOP = R"(
(define (domain shop)
  (:requirements :strips :typing :negative-preconditions)
  (:types place item)
  (:predicates
    (at ?p - place)
    (free)
    (holding ?i - item)
    (on ?i - item ?p - place)       ; the item is on this place
    (told ?i - item ?p - place)     ; somebody said that the item is there
    (looked ?i - item ?p - place))
  (:action go
    :parameters (?from ?to - place)
    :precondition (and (at ?from) (not (at ?to)))
    :effect (and (at ?to) (not (at ?from))))
  (:action look
    :parameters (?i - item ?p - place)
    :precondition (and (at ?p) (told ?i ?p) (not (looked ?i ?p)))
    :effect (on ?i ?p))
  (:action take
    :parameters (?i - item ?p - place)
    :precondition (and (at ?p) (on ?i ?p) (free))
    :effect (and (holding ?i) (not (on ?i ?p)) (not (free))))
  (:action put
    :parameters (?i - item ?p - place)
    :precondition (and (at ?p) (holding ?i))
    :effect (and (on ?i ?p) (free) (not (holding ?i)))))
)";

// ****************************************************************************
//! A skill that does its work at its second tick.
// ****************************************************************************
class Act final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_held While true, the skill does not end.
    Act(std::function<bool(robotik::RobotContext&)> p_work, bool const* p_held)
        : m_work(std::move(p_work)), m_held(p_held)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_ticks = 0;
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds) override
    {
        if (++m_ticks < 2 || *m_held)
        {
            return robotik::Status::RUNNING;
        }
        return m_work(p_context) ? robotik::Status::SUCCESS
                                 : robotik::Status::FAILURE;
    }

private:

    std::function<bool(robotik::RobotContext&)> m_work;
    bool const* m_held;
    int m_ticks = 0;
};

// ****************************************************************************
//! The shop, its robot, and a person who talks to it.
// ****************************************************************************
class Shop
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_role Role of the robot.
    //! @param p_script What the language model understands; empty: nobody
    //!   talks to the robot.
    //! @param p_start False: the first goal or the first fact starts it.
    explicit Shop(
        robotik::RoleSpec p_role,
        std::vector<robotik::ScriptedLanguageModel::Exchange> p_script = {},
        std::function<void(robotik::MissionSpec&)> const& p_change = {},
        bool p_start = true)
    {
        std::filesystem::path const domain =
            std::filesystem::path(testing::TempDir()) /
            "robotik_shop.domain.pddl";
        std::ofstream(domain) << SHOP;
        robotik::RobotRuntime& arm = m_team.addRobot(
            "arm", repoFile("tests/data/robots/simple_revolute_robot.urdf"));
        arm.addActuator<robotik::JointGroup>("joints");
        m_ear = &arm.addSensor<robotik::Microphone>("ear",
                                                    robotik::MicrophoneDesc{});
        arm.addActuator<robotik::Speaker>("voice");

        robotik::MissionSpec spec;
        spec.id = "shop";
        spec.role = std::move(p_role);
        spec.knowledge.domain = domain;
        spec.planner.max_replans = 4U;
        spec.planner.replan_delay = 0.05_s;
        if (!p_script.empty())
        {
            spec.dialog = robotik::DialogSpec{};
            spec.dialog->script = std::move(p_script);
            spec.dialog->on_busy = robotik::DialogSpec::OnBusy::Queue;
        }
        if (p_change)
        {
            p_change(spec);
        }
        robotik::require(m_team.activate());
        m_mission = std::make_unique<robotik::Mission>(
            m_team,
            spec,
            std::vector<robotik::PlanningEntity>{ { "door", "place" },
                                                  { "kitchen", "place" },
                                                  { "table", "place" },
                                                  { "tea", "item" },
                                                  { "Milk", "item" } });
        addSkills();
        addDomain();
        if (p_start)
        {
            m_mission->start();
        }
    }

    // -----------------------------------------------------------------------------
    //! A person says something.
    void say(std::string p_text, std::string p_speaker = "visitor")
    {
        m_ear->hear(robotik::Microphone::Heard{ .time = m_team.time(),
                                                .speaker = std::move(p_speaker),
                                                .id = "s",
                                                .text = std::move(p_text),
                                                .to = {},
                                                .tells = {},
                                                .asks = {} });
    }

    // -----------------------------------------------------------------------------
    //! Steps for this time; keeps what the robot says.
    void run(robotik::Seconds p_time)
    {
        auto* voice =
            m_team.robot().actuators().findFirst<robotik::Speaker>();
        robotik::Seconds const end = m_team.time() + p_time;
        while (m_team.time() < end)
        {
            robotik::stepMission(*m_mission, 0.01_s);
            for (robotik::Speaker::Sentence const& sentence : voice->takeSaid())
            {
                said.push_back(sentence.id);
                to.push_back(sentence.to);
                words.push_back(sentence.text);
            }
        }
    }

    // -----------------------------------------------------------------------------
    //! @return True when the robot said the sentence with this id.
    [[nodiscard]] bool hasSaid(std::string const& p_id) const
    {
        return std::ranges::find(said, p_id) != said.end();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Mission& mission()
    {
        return *m_mission;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Agenda const& agenda() const
    {
        return *m_mission->diagnostics().agenda;
    }

    std::string robot = "door";               //!< Where the robot is.
    std::map<std::string, std::string> items{ //!< Where the items are.
                                              { "tea", "kitchen" },
                                              { "Milk", "kitchen" }
    };
    std::map<std::string, std::string> known; //!< Where the robot saw them.
    bool lost = false; //!< The robot does not know where it is.
    std::string blind_at; //!< A place where the robot sees nothing.
    int puts = 0;      //!< Items put down.
    bool slow = false; //!< While true, no skill ends.
    //! What happens in the shop when the robot arrives somewhere.
    std::function<void(std::string const&)> on_arrival;
    std::string held;                         //!< Item carried.
    std::vector<std::string> trips;           //!< Places reached, in order.
    std::vector<std::string> said;            //!< Ids of the sentences.
    std::vector<std::string> words;           //!< Their words.
    std::vector<std::string> to;              //!< Whom they are for.

private:

    // -----------------------------------------------------------------------------
    //! One skill for every item and every place; none for another name.
    void addSkills()
    {
        using robotik::Args;
        using robotik::RobotContext;
        auto add = [this](std::string p_name,
                          std::function<bool(RobotContext&, Args)> p_work)
        {
            m_mission->skills().add(
                { .name = std::move(p_name) },
                [this, p_work](Args p_args) -> std::unique_ptr<robotik::Skill>
                {
                    std::vector<std::string> const args(p_args.begin(),
                                                        p_args.end());
                    if (std::ranges::find(PLACES, args.back()) == PLACES.end())
                    {
                        return nullptr;
                    }
                    return std::make_unique<Act>(
                        [p_work, args](RobotContext& p_context)
                        { return p_work(p_context, args); },
                        &slow);
                });
        };
        add("Go(?place)",
            [this](RobotContext&, Args p_args)
            {
                robot = p_args[0];
                trips.push_back(robot);
                if (on_arrival)
                {
                    on_arrival(robot);
                }
                return true;
            });
        add("Look(?item, ?place)",
            [this](RobotContext& p_context, Args p_args)
            {
                if (items[p_args[0]] == p_args[1])
                {
                    known[p_args[0]] = p_args[1];
                    return true;
                }
                p_context.beliefs.remember(
                    "looked " + p_args[0] + " " + p_args[1], 1.0);
                return false;
            });
        add("Take(?item, ?place)",
            [this](RobotContext&, Args p_args)
            {
                held = p_args[0];
                items.erase(held);
                known.erase(held);
                return true;
            });
        add("Put(?item, ?place)",
            [this](RobotContext&, Args p_args)
            {
                ++puts;
                held.clear();
                items[p_args[0]] = p_args[1];
                known[p_args[0]] = p_args[1];
                return true;
            });
    }

    // -----------------------------------------------------------------------------
    void addDomain()
    {
        using robotik::Args;
        using robotik::CellContext;
        robotik::PlanningDomain& domain = m_mission->planning();
        domain.observe("at",
                       [this](CellContext const&, Args p_args)
                       { return !lost && robot == p_args[0]; });
        domain.observe(
            "free", [this](CellContext const&, Args) { return held.empty(); });
        domain.observe("holding",
                       [this](CellContext const&, Args p_args)
                       { return held == p_args[0]; });
        domain.observe("on",
                       [this](CellContext const&, Args p_args)
                       {
                           if (p_args[1] == blind_at)
                           {
                               return robotik::Truth::Unknown;
                           }
                           auto const seen = known.find(p_args[0]);
                           return robotik::truth(seen != known.end() &&
                                                 seen->second == p_args[1]);
                       });
        domain.observe("looked",
                       [](CellContext const& p_context, Args p_args)
                       {
                           return p_context.beliefs
                                      .recall("looked " + p_args[0] + " " +
                                              p_args[1])
                                      .value_or(0.0) > 0.0;
                       });
        // The other actions run the skill of their name.
        domain.bind("go", { "Go({1})" });
        // The kitchen is the farthest place.
        domain.estimate(
            "on",
            [this](CellContext const&, Args p_args) -> std::optional<double>
            {
                auto const seen = known.find(p_args[0]);
                return seen == known.end()
                           ? std::nullopt
                           : std::optional<double>(seen->second == robot ? 0.0
                                                                         : 1.0);
            });
        if (!robotik::hasGoals(m_mission->spec()))
        {
            return; // A shop with a tree: nobody plans.
        }
        domain.offer("on");
        domain.ask("told",
                   "Where is the {0}?",
                   [](robotik::Beliefs& p_beliefs, Args p_args)
                   {
                       p_beliefs.remember(
                           "looked " + p_args[0] + " " + p_args[1], 0.0);
                   });
    }

    static constexpr std::array<std::string_view, 3> PLACES{ "door",
                                                             "kitchen",
                                                             "table" };

    robotik::RoboticCell m_team;
    robotik::Microphone* m_ear = nullptr;
    std::unique_ptr<robotik::Mission> m_mission;
};

// -----------------------------------------------------------------------------
//! Literals from their text.
static std::vector<robotik::Literal>
literals(std::vector<char const*> const& p_texts)
{
    std::vector<robotik::Literal> result;
    for (char const* text : p_texts)
    {
        result.push_back(robotik::parsePattern(text).take());
    }
    return result;
}

// -----------------------------------------------------------------------------
//! A waiter who waits at the door.
static robotik::RoleSpec waiter()
{
    return { .serve = literals({ "(on ?item ?place)" }),
             .rest = literals({ "(at door)" }) };
}

// -----------------------------------------------------------------------------
//! What the visitor may say in these tests, as a language model reads it.
static std::vector<robotik::ScriptedLanguageModel::Exchange> visitor()
{
    return { { .heard = "Tea, please",
               .call = "achieve_on",
               .args = { { "item", "tea" }, { "place", "table" } } },
             { .heard = "Milk, please",
               .call = "achieve_on",
               .args = { { "item", "Milk" }, { "place", "table" } } },
             { .heard = "In the kitchen",
               .call = "tell_told",
               .args = { { "place", "kitchen" } } },
             { .heard = "On the table",
               .call = "tell_told",
               .args = { { "place", "table" } } },
             { .heard = "The milk is in the kitchen",
               .call = "tell_told",
               .args = { { "item", "Milk" }, { "place", "kitchen" } } },
             { .heard = "No idea", .does_not_know = true } };
}

// -----------------------------------------------------------------------------
TEST(Role, TheRobotAsksWhatItMissesThenServesAndGoesBack)
{
    Shop shop(waiter(), visitor());
    shop.run(1.0_s);
    EXPECT_TRUE(shop.said.empty()) << "nobody talked to it";
    EXPECT_FALSE(shop.agenda().isBusy());

    // Nobody told where the tea is: no plan, so the robot asks. No line of
    // the role says so.
    shop.say("Tea, please");
    shop.run(2.0_s);
    ASSERT_TRUE(shop.hasSaid("ask_place"));
    EXPECT_NE(std::ranges::find(shop.words, "Where is the tea?"),
              shop.words.end());
    EXPECT_TRUE(shop.agenda().isParked());

    shop.say("In the kitchen");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(shop.trips,
              (std::vector<std::string>{ "kitchen", "table", "door" }));
    robotik::Agenda const& agenda = shop.agenda();
    EXPECT_TRUE(agenda.isDone());
    EXPECT_EQ(agenda.countDone(), 1U);
    EXPECT_EQ(agenda.countFailed(), 0U);
    EXPECT_EQ(agenda.countQuestions(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Role, AWrongAnswerIsTriedOnceThenTheRobotSaysItCannot)
{
    Shop shop(waiter(), visitor());
    shop.say("Tea, please");
    shop.run(1.0_s);
    shop.say("On the table"); // it is not
    shop.run(3.0_s);
    EXPECT_TRUE(
        shop.mission().beliefs().recall("looked tea table").has_value());
    EXPECT_TRUE(shop.hasSaid("failed"));
    EXPECT_EQ(std::ranges::count(shop.said, "ask_place"), 1)
        << "the same question is not asked twice for one goal";
    EXPECT_EQ(shop.robot, "door");
    EXPECT_EQ(shop.agenda().countFailed(), 1U);

    // For another request, the question may be asked again.
    shop.say("Tea, please");
    shop.run(1.0_s);
    EXPECT_EQ(std::ranges::count(shop.said, "ask_place"), 2);
    shop.say("In the kitchen");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Role, APersonWhoDoesNotKnowEndsTheGoal)
{
    Shop shop(waiter(), visitor());
    shop.say("Tea, please");
    shop.run(1.0_s);
    shop.say("No idea");
    shop.run(1.0_s);
    EXPECT_TRUE(shop.hasSaid("cannot_fill"));
    EXPECT_FALSE(shop.agenda().isBusy());
    EXPECT_EQ(shop.agenda().countFailed(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Role, APersonWhoLeavesDoesNotBlockTheRobot)
{
    robotik::RoleSpec role = waiter();
    role.patience = 2.0_s;
    Shop shop(role, visitor());
    shop.say("Tea, please");
    shop.run(1.5_s);
    EXPECT_TRUE(shop.agenda().isParked());
    shop.run(2.0_s);
    EXPECT_FALSE(shop.agenda().isBusy());
    EXPECT_TRUE(shop.hasSaid("failed"));
    // The next request starts from a clean form.
    shop.say("The milk is in the kitchen");
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["Milk"], "table");
}

// -----------------------------------------------------------------------------
TEST(Role, NoQuestionWhenNoAnswerHelps)
{
    // The robot is lost: wherever the tea is, there is no plan. A person is
    // not asked for nothing.
    Shop shop(waiter(), visitor());
    shop.lost = true;
    shop.say("Tea, please");
    shop.run(2.0_s);
    EXPECT_FALSE(shop.hasSaid("ask_place"));
    ASSERT_TRUE(shop.hasSaid("failed"));
    EXPECT_NE(
        std::ranges::find(shop.words, "I cannot do it: I see no way to do it."),
        shop.words.end());
    EXPECT_EQ(shop.agenda().countQuestions(), 0U);
}

// -----------------------------------------------------------------------------
TEST(Role, TheRobotThinksInTheBackgroundBeforeItAsks)
{
    // The same dialog when each search lasts: the robot goes on meanwhile.
    for (bool const background : { false, true })
    {
        Shop shop(waiter(),
                  visitor(),
                  [background](robotik::MissionSpec& p_spec)
                  {
                      p_spec.planner.latency = 0.05_s;
                      p_spec.planner.background = background;
                  });
        auto runUntil = [&shop](auto p_done)
        {
            for (int i = 0; i < 2000 && !p_done(); ++i)
            {
                shop.run(0.05_s);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        };
        shop.say("Tea, please");
        runUntil([&] { return shop.hasSaid("ask_place"); });
        ASSERT_TRUE(shop.hasSaid("ask_place"));
        shop.say("In the kitchen");
        runUntil(
            [&]
            { return shop.items["tea"] == "table" && shop.robot == "door"; });
        EXPECT_EQ(shop.items["tea"], "table");
        EXPECT_EQ(shop.robot, "door");
    }
}

// -----------------------------------------------------------------------------
TEST(Role, AStepWhoseConditionIsGoneIsNotStarted)
{
    // On the way to the table the tea falls and rolls back to the kitchen.
    // Without tea in hand, there is nothing to put down.
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    bool fell = false;
    shop.on_arrival = [&](std::string const& p_place)
    {
        if (p_place == "table" && !fell)
        {
            fell = true;
            shop.held.clear();
            shop.items["tea"] = "kitchen";
        }
    };
    shop.say("Tea, please");
    shop.run(4.0_s);
    EXPECT_TRUE(fell);
    EXPECT_EQ(shop.puts, 1) << "an empty hand puts nothing down";
    EXPECT_EQ(shop.items["tea"], "table") << "it went back to get it";
    EXPECT_EQ(shop.agenda().countDone(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Role, WhatAPersonSaysIsABeliefWithItsSource)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea table)", "(told milk table)" });
              });
    shop.say("The milk is in the kitchen");
    shop.run(0.5_s);
    auto const told = shop.mission().beliefs().told();
    ASSERT_EQ(told.size(), 1U);
    EXPECT_EQ(told[0].predicate, "told");
    EXPECT_EQ(told[0].args, (std::vector<std::string>{ "Milk", "kitchen" }));
    EXPECT_EQ(told[0].speaker, "visitor");

    // It wins over what the scenario supposed, for the milk only.
    std::string const problem =
        shop.mission().diagnostics().planner->problem(
            shop.mission().cellContext());
    EXPECT_NE(problem.find("(told milk kitchen)"), std::string::npos)
        << problem;
    EXPECT_EQ(problem.find("(told milk table)"), std::string::npos);
    EXPECT_NE(problem.find("(told tea table)"), std::string::npos);

    // Another run starts without it.
    shop.mission().reset();
    EXPECT_TRUE(shop.mission().beliefs().told().empty());
}

// -----------------------------------------------------------------------------
TEST(Role, RequestsWaitForTheirTurn)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea kitchen)", "(told milk kitchen)" });
              });
    shop.say("Tea, please");
    shop.run(0.05_s);
    shop.say("Milk, please");
    shop.run(5.0_s);
    EXPECT_TRUE(shop.hasSaid("queued"));
    EXPECT_FALSE(shop.hasSaid("ask_place"));
    // Both are served, and the robot goes back once, at the end.
    EXPECT_EQ(shop.trips,
              (std::vector<std::string>{
                  "kitchen", "table", "kitchen", "table", "door" }));
    EXPECT_EQ(shop.agenda().countDone(), 2U);
}

// -----------------------------------------------------------------------------
TEST(Role, ARequestInterruptsTheRest)
{
    robotik::RoleSpec role = waiter();
    role.rest = literals({ "(at kitchen)" });
    Shop shop(role,
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    ASSERT_FALSE(shop.agenda().isDone()) << "it has to go to its place";
    shop.say("Tea, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(shop.robot, "kitchen") << "it still goes back";
}

// -----------------------------------------------------------------------------
TEST(Role, StopDropsEveryGoal)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea kitchen)", "(told milk kitchen)" });
              });
    shop.say("Tea, please");
    shop.say("Milk, please");
    shop.run(0.05_s);
    shop.say("Stop!");
    shop.run(2.0_s);
    EXPECT_TRUE(shop.agenda().isDone());
    EXPECT_EQ(shop.items["Milk"], "kitchen");
    EXPECT_TRUE(std::ranges::find(shop.trips, "door") == shop.trips.end())
        << "a robot told to stop does not walk back";
}

// -----------------------------------------------------------------------------
TEST(Role, StopEndsTheSkillInProgress)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    shop.slow = true;
    shop.say("Tea, please");
    shop.run(0.5_s);
    robotik::SkillScheduler const& skills = shop.mission().skills();
    robotik::SkillId const go = skills.find("Go(kitchen)");
    ASSERT_EQ(skills.state(go), robotik::SkillState::Running);
    shop.say("Stop!");
    shop.run(0.5_s);
    EXPECT_NE(skills.state(go), robotik::SkillState::Running);
    shop.slow = false;
    shop.run(1.0_s);
    EXPECT_TRUE(shop.trips.empty()) << "it does not walk any more";
}

// -----------------------------------------------------------------------------
TEST(Role, WhatIsServedMayBeFixedByTheRole)
{
    // (on ?item table): the place is never asked.
    robotik::RoleSpec role = waiter();
    role.serve = literals({ "(on ?item table)" });
    Shop shop(role,
              { { .heard = "Tea!",
                  .call = "achieve_on",
                  .args = { { "item", "tea" } } } },
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    shop.say("Tea!");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_FALSE(shop.hasSaid("ask_place"));
}

// -----------------------------------------------------------------------------
TEST(Role, AFixedPlaceIsNotChangedByTheModel)
{
    // The role serves this table only. A person, or a model that makes a
    // mistake, says another place: the robot does not go there, nor does it
    // serve somewhere else without a word.
    robotik::RoleSpec role = waiter();
    role.serve = literals({ "(on ?item table)" });
    Shop shop(role,
              { { .heard = "Tea at the door",
                  .call = "achieve_on",
                  .args = { { "item", "tea" }, { "place", "door" } } } },
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    shop.say("Tea at the door");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "kitchen");
    EXPECT_FALSE(shop.said.empty()) << "the person is told";
    EXPECT_FALSE(shop.agenda().isBusy());
}

// -----------------------------------------------------------------------------
//! Writes a behavior tree that runs these skills in order.
//! @return The file.
static std::filesystem::path tree(std::string const& p_name,
                                  std::vector<std::string> const& p_skills)
{
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / p_name;
    std::ofstream out(file);
    out << "BehaviorTree:\n  Sequence:\n    children:\n";
    for (std::string const& skill : p_skills)
    {
        out << "      - Action: { name: \"" << skill << "\" }\n";
    }
    return file;
}

// -----------------------------------------------------------------------------
//! How somebody who knows the shop serves: everything is in the kitchen.
static robotik::Recipe fromTheKitchen()
{
    return { .achieves = literals({ "(on ?item ?place)" }).front(),
             .behavior_tree = tree("kitchen.bt.yaml",
                                   { "Go(kitchen)",
                                     "Look(${item}, kitchen)",
                                     "Take(${item}, kitchen)",
                                     "Go(${place})",
                                     "Put(${item}, ${place})" }) };
}

// -----------------------------------------------------------------------------
//! The tries of a run, without the returns to the door.
static std::vector<robotik::Attempt> attempts(robotik::Mission const& p_mission)
{
    std::vector<robotik::Attempt> result;
    std::ranges::copy_if(p_mission.diagnostics().attempts,
                         std::back_inserter(result),
                         [](robotik::Attempt const& p_attempt)
                         { return p_attempt.goal != "(at door)"; });
    return result;
}

// -----------------------------------------------------------------------------
//! The same, in two words each: "kitchen.bt.yaml reached".
static std::vector<std::string> tries(robotik::Mission const& p_mission)
{
    std::vector<std::string> result;
    for (robotik::Attempt const& attempt : attempts(p_mission))
    {
        result.push_back(attempt.method + " " +
                         robotik::toString(attempt.result));
    }
    return result;
}

using Tries = std::vector<std::string>;

// -----------------------------------------------------------------------------
TEST(Recipe, ServesWithoutThePlanner)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    Shop shop(role, visitor());
    // Nobody told where the milk is: the planner would have to ask.
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["Milk"], "table") << "the id keeps its capital";
    EXPECT_FALSE(shop.hasSaid("ask_place"));
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml reached" }));
    EXPECT_EQ(shop.robot, "door");
    EXPECT_EQ(shop.mission().metrics().get("mission.recipes"), 1.0);

    // Asked again: it is there already, nothing moves.
    shop.trips.clear();
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_TRUE(shop.trips.empty());
    EXPECT_EQ(shop.agenda().countDone(), 2U);
}

// -----------------------------------------------------------------------------
TEST(Recipe, ThePlannerTakesOverWhereTheRecipeFailed)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    Shop shop(role,
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea door)" }); });
    shop.items["tea"] = "door";
    shop.say("Tea, please");
    shop.run(4.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(tries(shop.mission()),
              (Tries{ "kitchen.bt.yaml failed", "plan reached" }));
    EXPECT_EQ(shop.trips.front(), "kitchen");
    EXPECT_EQ(shop.agenda().countDone(), 1U);
    EXPECT_EQ(shop.agenda().countFailed(), 0U)
        << "a recipe that fails is not a goal that fails";
}

// -----------------------------------------------------------------------------
TEST(Recipe, ThePlanKeepsWhatTheRobotHolds)
{
    // The tree fails with the tea in the hand: the planner goes on from
    // there, without a second trip to the kitchen.
    robotik::RoleSpec role = waiter();
    role.recipes = { { .achieves = literals({ "(on ?item table)" }).front(),
                       .behavior_tree = tree("clumsy.bt.yaml",
                                             { "Go(kitchen)",
                                               "Look(${item}, kitchen)",
                                               "Take(${item}, kitchen)",
                                               "Look(${item}, door)" }) } };
    Shop shop(role, visitor());
    shop.say("Tea, please");
    shop.run(4.0_s);
    EXPECT_EQ(tries(shop.mission()),
              (Tries{ "clumsy.bt.yaml failed", "plan reached" }));
    EXPECT_EQ(shop.trips,
              (std::vector<std::string>{ "kitchen", "table", "door" }));
}

// -----------------------------------------------------------------------------
TEST(Recipe, ItsEndIsNotAProof)
{
    // This tree ends well and serves nothing.
    robotik::RoleSpec role = waiter();
    role.recipes = { { .achieves = literals({ "(on ?item table)" }).front(),
                       .behavior_tree =
                           tree("lazy.bt.yaml", { "Go(table)" }) } };
    Shop shop(role,
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    shop.say("Tea, please");
    shop.run(4.0_s);
    ASSERT_FALSE(attempts(shop.mission()).empty());
    robotik::Attempt const first = attempts(shop.mission()).front();
    EXPECT_EQ(first.result, robotik::Attempt::Result::Failed);
    EXPECT_NE(first.why.find("(on tea table) is not true"), std::string::npos)
        << first.why;
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Recipe, TheFirstOneThatMayStartIsTaken)
{
    robotik::RoleSpec role = waiter();
    robotik::Recipe careful = fromTheKitchen();
    careful.when =
        literals({ "(told ?item kitchen)", "(not (holding ?item))" });
    robotik::Recipe other = fromTheKitchen();
    other.behavior_tree = tree("door.bt.yaml",
                               { "Go(door)",
                                 "Look(${item}, door)",
                                 "Take(${item}, door)",
                                 "Go(${place})",
                                 "Put(${item}, ${place})" });
    role.recipes = { careful, other };
    Shop shop(role, visitor());
    shop.items["tea"] = "door";
    shop.say("Tea, please");
    shop.run(3.0_s);
    std::vector<robotik::Attempt> const made = attempts(shop.mission());
    ASSERT_GE(made.size(), 2U);
    EXPECT_EQ(made[0].result, robotik::Attempt::Result::Skipped);
    EXPECT_EQ(made[0].why, "(told tea kitchen) is not true");
    EXPECT_EQ(tries(shop.mission())[1], "door.bt.yaml reached");

    // What a person says counts.
    shop.say("The milk is in the kitchen");
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_EQ(
        std::ranges::count(tries(shop.mission()), "kitchen.bt.yaml reached"),
        1);
}

// -----------------------------------------------------------------------------
TEST(Recipe, AnExclusiveOneIsNeverReplacedByAPlan)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    role.recipes.front().exclusive = true;
    Shop shop(role,
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea door)" }); });
    shop.items["tea"] = "door";
    shop.say("Tea, please");
    shop.run(4.0_s);
    EXPECT_EQ(shop.items["tea"], "door") << "the planner knew how";
    EXPECT_TRUE(shop.hasSaid("failed"));
    EXPECT_FALSE(shop.hasSaid("ask_place"));
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml failed" }));
    EXPECT_EQ(shop.agenda().countFailed(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Recipe, ATimeoutEndsItsSkills)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    role.recipes.front().timeout = 0.5_s;
    role.recipes.front().exclusive = true;
    role.rest.clear();
    Shop shop(role, visitor());
    shop.slow = true;
    shop.say("Tea, please");
    shop.run(0.4_s);
    robotik::SkillScheduler const& skills = shop.mission().skills();
    robotik::SkillId const go = skills.find("Go(kitchen)");
    EXPECT_EQ(skills.state(go), robotik::SkillState::Running);
    shop.run(0.4_s);
    EXPECT_NE(skills.state(go), robotik::SkillState::Running);
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml failed" }));
    EXPECT_EQ(shop.mission().diagnostics().attempts.front().why,
              "it lasts too long");
}

// -----------------------------------------------------------------------------
TEST(Recipe, StopEndsItAndANewFactDoesNot)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    Shop shop(role, visitor());
    shop.slow = true;
    shop.say("Tea, please");
    shop.run(0.5_s);
    // A sequence that starts again in the middle may drop what it holds.
    shop.say("The milk is in the kitchen");
    shop.run(0.5_s);
    EXPECT_EQ(shop.mission().beliefs().told().size(), 1U);
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml running" }));

    shop.say("Stop!");
    shop.run(0.5_s);
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml dropped" }));
    EXPECT_EQ(shop.mission().diagnostics().tree, nullptr);
    robotik::SkillScheduler const& skills = shop.mission().skills();
    EXPECT_NE(skills.state(skills.find("Go(kitchen)")),
              robotik::SkillState::Running);
    shop.slow = false;
    shop.run(1.0_s);
    EXPECT_TRUE(shop.trips.empty());
}

// -----------------------------------------------------------------------------
//! A GRAFCET that runs one skill, then ends in step 1.
static robotik::GrafcetSpec grafcetOf(std::string const& p_skill)
{
    robotik::GrafcetSpec spec;
    spec.file = std::filesystem::path(testing::TempDir()) / "go.grafcet.json";
    spec.success = "X1";
    std::ofstream(spec.file) << R"json({
  "revision": 5, "type": "GRAFCET",
  "nets": [{ "name": "Shop",
    "places": [
      { "id": 0, "caption": "Go", "tokens": 1, "x": 0, "y": 0 },
      { "id": 1, "caption": "End", "tokens": 0, "x": 0, "y": 100 }],
    "transitions": [
      { "id": 0, "caption": "done()json"
                             << p_skill << R"json()", "x": 0, "y": 50 }],
    "arcs": [{ "from": "P0", "to": "T0" }, { "from": "T0", "to": "P1" }],
    "actions": [{ "place_id": 0, "qualifier": "N", "name": ")json"
                             << p_skill << R"json(" }]
  }]
})json";
    return spec;
}

// -----------------------------------------------------------------------------
//! The one that goes to the kitchen.
static robotik::GrafcetSpec grafcetToTheKitchen()
{
    return grafcetOf("Go(kitchen)");
}

// -----------------------------------------------------------------------------
TEST(Recipe, AGrafcetReachesAGoalToo)
{
    robotik::RoleSpec role;
    role.goals = { literals({ "(at kitchen)" }) };
    role.recipes = { { .achieves = literals({ "(at kitchen)" }).front(),
                       .grafcet = grafcetToTheKitchen() } };
    Shop shop(role);
    EXPECT_EQ(robotik::run(shop.mission(), 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(tries(shop.mission()), (Tries{ "go.grafcet.json reached" }));
    EXPECT_EQ(shop.robot, "kitchen");

    // The same run after a reset: the GRAFCET starts at its first step.
    shop.robot = "door";
    shop.mission().reset();
    EXPECT_EQ(robotik::run(shop.mission(), 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(shop.trips, (std::vector<std::string>{ "kitchen", "kitchen" }));

    // Dropped in the middle, its skill ends.
    role.recipes.front().timeout = 0.2_s;
    role.recipes.front().exclusive = true;
    Shop slow(role);
    slow.slow = true;
    EXPECT_EQ(robotik::run(slow.mission(), 5.0_s), robotik::Status::FAILURE);
    robotik::stepMission(slow.mission(), 0.01_s);
    robotik::SkillScheduler const& skills = slow.mission().skills();
    EXPECT_NE(skills.state(skills.find("Go(kitchen)")),
              robotik::SkillState::Running);
}

// -----------------------------------------------------------------------------
//! A shop whose controller is this tree.
static std::string
treeError(std::string const& p_text,
          std::map<std::string, std::string, std::less<>> p_arguments = {},
          std::string* p_place = nullptr)
{
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / "generic.bt.yaml";
    std::ofstream(file) << p_text;
    try
    {
        Shop shop({},
                  {},
                  [&](robotik::MissionSpec& p_spec)
                  {
                      p_spec.knowledge = {};
                      p_spec.controller.behavior_tree = file;
                      p_spec.controller.arguments = p_arguments;
                  });
        (void)robotik::run(shop.mission(), 5.0_s);
        if (p_place != nullptr)
        {
            *p_place = shop.items["tea"] + " " + shop.items["Milk"];
        }
    }
    catch (std::exception const& what)
    {
        return what.what();
    }
    return {};
}

// -----------------------------------------------------------------------------
TEST(Tree, OneTreeServesEveryObject)
{
    // The keys go through the parameters of a subtree too.
    std::string const text = R"yaml(
Blackboard: { object: tea, goal: door }
SubTrees:
  Fetch:
    Sequence:
      children:
        - Action: { name: "Go(${from})" }
        - Action: { name: "Take(${what}, ${from})" }
BehaviorTree:
  Sequence:
    children:
      - SubTree: { reference: Fetch, parameters: { what: "${object}", from: kitchen } }
      - Action: { name: "Go(${goal})" }
      - Action: { name: "Put(${object}, ${goal})" }
)yaml";
    std::string places;
    EXPECT_EQ(treeError(text, {}, &places), "");
    EXPECT_EQ(places, "door kitchen") << "the defaults of the file";
    EXPECT_EQ(treeError(text, { { "object", "Milk" } }, &places), "");
    EXPECT_EQ(places, "kitchen door") << "the argument of the scenario";
    EXPECT_EQ(
        treeError(text, { { "object", "Milk" }, { "goal", "table" } }, &places),
        "");
    EXPECT_EQ(places, "kitchen table");
}

// -----------------------------------------------------------------------------
TEST(Tree, AKeyMayChangeDuringTheRun)
{
    std::string places;
    EXPECT_EQ(treeError(R"yaml(
BehaviorTree:
  Sequence:
    children:
      - Action: { name: "Go(kitchen)" }
      - SetBlackboard: { key: object, value: Milk }
      - Action: { name: "Take(${object}, kitchen)" }
      - Action: { name: "Go(table)" }
      - Action: { name: "Put(${object}, table)" }
)yaml",
                        {},
                        &places),
              "");
    EXPECT_EQ(places, "kitchen table");
}

// -----------------------------------------------------------------------------
TEST(Tree, WrongNamesAreFoundBeforeTheRun)
{
    auto has = [](std::string const& p_error, std::string const& p_words)
    {
        EXPECT_NE(p_error.find(p_words), std::string::npos)
            << p_words << " / " << p_error;
    };
    std::string const go =
        "BehaviorTree:\n  Action: { name: \"Go(${where})\" }\n";
    has(treeError("BehaviorTree:\n  Action: { name: \"Fly(${where})\" }\n"),
        "no skill has such a name");
    has(treeError(go, { { "where", "moon" } }), "no skill 'Go(moon)'");
    has(treeError(go, { { "were", "door" } }), "'were' is not used");
    // Through a subtree.
    has(treeError("SubTrees:\n  S:\n    Action: { name: \"Go(${to})\" }\n"
                  "BehaviorTree:\n  SubTree: { reference: S, parameters: "
                  "{ to: \"${where}\" } }\n",
                  { { "where", "moon" } }),
        "no skill 'Go(moon)'");
    // A key without value is known only at the run: the tree fails there.
    EXPECT_EQ(treeError(go), "");
}

// -----------------------------------------------------------------------------
TEST(Role, AQuestionIsAboutTheObjectsWithAName)
{
    // "Find the tea": the place is any place, and the tea has a name.
    Shop shop(waiter(), visitor());
    robotik::Mission& mission = shop.mission();
    robotik::Goal const found = robotik::parseGoal("(on tea ?place)").take();
    robotik::GoalId const tea = mission.submit(found, "visitor").take();
    shop.run(1.0_s);
    EXPECT_NE(std::ranges::find(shop.words, "Where is the tea?"),
              shop.words.end());
    shop.say("In the kitchen");
    shop.run(3.0_s);
    EXPECT_EQ(mission.goalState(tea), robotik::GoalState::Reached);
    EXPECT_EQ(mission.evaluate("(on tea ?place)").take(), robotik::Truth::True);
    EXPECT_EQ(mission.evaluate("(on milk ?place)").take(),
              robotik::Truth::False);
    EXPECT_FALSE(mission.evaluate("(on table ?place)"));

    // Any item, here: no name, nobody to ask about.
    shop.said.clear();
    robotik::GoalId const any =
        mission.submit(robotik::parseGoal("(on ?item door)").take(), "visitor")
            .take();
    shop.items["tea"] = "nowhere";
    shop.known.clear();
    shop.run(2.0_s);
    EXPECT_EQ(mission.goalState(any), robotik::GoalState::Failed);
    EXPECT_FALSE(shop.hasSaid("ask_place"));
}

// -----------------------------------------------------------------------------
//! What the visitor answers to "which one?".
static std::vector<robotik::ScriptedLanguageModel::Exchange> chooser()
{
    return { { .heard = "The white one",
               .call = "choose",
               .args = { { "object", "Milk" } } },
             { .heard = "The red one",
               .call = "choose",
               .args = { { "object", "wine" } } },
             { .heard = "I do not mind", .does_not_know = true } };
}

// -----------------------------------------------------------------------------
//! A shop whose robot sees both items on the table.
static void seeBoth(Shop& p_shop)
{
    for (char const* const item : { "tea", "Milk" })
    {
        p_shop.items[item] = "table";
        p_shop.known[item] = "table";
    }
}

//! "Bring the item of the table to the door."
static constexpr char const* FROM_THE_TABLE =
    "(and (now (on ?i table)) (on ?i door))";

// -----------------------------------------------------------------------------
TEST(Choice, ThePersonSaysWhichOne)
{
    Shop shop(waiter(), chooser());
    seeBoth(shop);
    robotik::Mission& mission = shop.mission();
    robotik::Goal const goal = robotik::parseGoal(FROM_THE_TABLE).take();
    robotik::GoalId const id = mission.submit(goal, "visitor").take();
    shop.run(0.5_s);
    EXPECT_TRUE(shop.hasSaid("ask_object"));
    EXPECT_NE(std::ranges::find(shop.words, "Which item: tea or Milk?"),
              shop.words.end());
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Asking);
    EXPECT_TRUE(shop.trips.empty()) << "it does not guess";

    // Not one of them: it asks again.
    shop.say("The red one");
    shop.run(0.5_s);
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Asking);
    EXPECT_EQ(std::ranges::count(shop.said, "ask_object"), 2);

    shop.say("The white one");
    shop.run(3.0_s);
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["Milk"], "door");
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_FALSE(shop.hasSaid("withdrawn"));
    // The tries name the object, not the description.
    EXPECT_EQ(attempts(mission).back().goal, "(on Milk door)");

    // One is left on the table: nothing to ask.
    ASSERT_TRUE(mission.submit(goal, "visitor"));
    shop.run(3.0_s);
    EXPECT_EQ(std::ranges::count(shop.said, "ask_object"), 2);
    EXPECT_EQ(shop.items["tea"], "door");
}

// -----------------------------------------------------------------------------
TEST(Choice, AnybodyMayNotMind)
{
    Shop shop(waiter(), chooser());
    seeBoth(shop);
    robotik::Mission& mission = shop.mission();
    robotik::GoalId const id =
        mission.submit(robotik::parseGoal(FROM_THE_TABLE).take(), "visitor")
            .take();
    shop.run(0.5_s);
    shop.say("I do not mind");
    shop.run(3.0_s);
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["tea"], "door") << "the first one";
}

// -----------------------------------------------------------------------------
TEST(Choice, AnInterfaceMayAnswerToo)
{
    Shop shop(waiter(), chooser());
    seeBoth(shop);
    robotik::Mission& mission = shop.mission();
    EXPECT_FALSE(mission.choose("tea")) << "nobody asked";
    robotik::GoalId const id = mission.submit(FROM_THE_TABLE).take();
    shop.run(0.5_s);
    EXPECT_FALSE(mission.choose("sofa"));
    EXPECT_TRUE(mission.choose("tea"));
    shop.run(3.0_s);
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["tea"], "door");
    EXPECT_FALSE(mission.choose("tea"));

    // Nobody answers: the robot does not wait for ever.
    seeBoth(shop);
    robotik::RoleSpec patient = waiter();
    patient.patience = 1.0_s;
    Shop alone(patient, chooser());
    seeBoth(alone);
    robotik::GoalId const late = alone.mission().submit(FROM_THE_TABLE).take();
    alone.run(2.0_s);
    EXPECT_EQ(alone.mission().goalState(late), robotik::GoalState::Failed);
    EXPECT_NE(std::ranges::find(
                  alone.words,
                  "I cannot do it: I do not know which object you mean."),
              alone.words.end());
}

// -----------------------------------------------------------------------------
TEST(Choice, AProgramGetsTheCandidates)
{
    // Nobody to ask: the reason names them, and nothing moves.
    Shop shop({});
    seeBoth(shop);
    robotik::Mission& mission = shop.mission();
    robotik::Result<void> done = robotik::run(mission, FROM_THE_TABLE, 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("?i may be tea or Milk: say which one"),
              std::string::npos)
        << done.error();
    EXPECT_TRUE(shop.trips.empty());

    // It finds them itself.
    std::vector<std::string> found;
    for (robotik::Match const& match : mission.query("(on ?i table)").take())
    {
        found.push_back(match.objects.at("i"));
    }
    EXPECT_EQ(found, (std::vector<std::string>{ "tea", "Milk" }));
    EXPECT_FALSE(mission.query("(on ?i ?i)"));

    // Two facts leave one object: no question, and the object stays the same
    // although it leaves the table on the way.
    mission.learn({ "told", { "Milk", "kitchen" }, "me" });
    done = robotik::run(mission,
                        "(and (now (on ?i table) (told ?i kitchen)) "
                        "(on ?i door))",
                        10.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["Milk"], "door");
    EXPECT_EQ(shop.items["tea"], "table");

    // Nothing fits; or the robot cannot tell.
    done = robotik::run(
        mission, "(and (now (on ?i kitchen)) (on ?i door))", 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("no object fits"), std::string::npos)
        << done.error();
    shop.blind_at = "kitchen";
    done = robotik::run(
        mission, "(and (now (on ?i kitchen)) (on ?i door))", 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("does not know which object"),
              std::string::npos)
        << done.error();

    // Checked before the run, as the rest of the goal.
    EXPECT_NE(mission.submit("(and (now (under ?i table)) (on ?i door))")
                  .error()
                  .find("unknown predicate"),
              std::string::npos);
    EXPECT_NE(mission.submit("(now (on ?i table))").error().find("nothing to"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Choice, ADescriptionWithoutVariableIsACondition)
{
    Shop shop({});
    shop.known["tea"] = "kitchen";
    robotik::Mission& mission = shop.mission();
    robotik::Result<void> done = robotik::run(
        mission, "(and (now (on tea kitchen)) (on tea table))", 5.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["tea"], "table");

    // The tea is no longer there: the goal has no reason to start.
    done = robotik::run(
        mission, "(and (now (on tea kitchen)) (on tea door))", 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("(on tea kitchen): not true now"),
              std::string::npos)
        << done.error();
    EXPECT_EQ(shop.items["tea"], "table");

    // Unknown is not true.
    shop.blind_at = "kitchen";
    done = robotik::run(
        mission, "(and (now (on Milk kitchen)) (on tea door))", 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("does not know whether it is true now"),
              std::string::npos)
        << done.error();

    // A variable that the end does not name: one object is enough.
    done = robotik::run(
        mission, "(and (now (on ?any table)) (on tea door))", 5.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["tea"], "door");
}

// -----------------------------------------------------------------------------
TEST(Choice, TheNameOfAVariableChangesNothing)
{
    // Each item is somewhere else, so a place chosen first would choose the
    // item too.
    for (char const* const where : { "?from", "?where", "?a", "?z" })
    {
        SCOPED_TRACE(where);
        Shop shop({});
        shop.items = { { "tea", "kitchen" }, { "Milk", "table" } };
        shop.known = shop.items;
        robotik::Result<void> const done = robotik::run(
            shop.mission(),
            "(and (now (on ?item " + std::string(where) + ")) (on ?item door))",
            5.0_s);
        ASSERT_FALSE(done);
        EXPECT_NE(done.error().find("?item may be tea or Milk"),
                  std::string::npos)
            << done.error();
        EXPECT_TRUE(shop.trips.empty());
    }
}

// -----------------------------------------------------------------------------
TEST(Choice, TheObjectStaysTheSameWhileThePersonThinks)
{
    Shop shop(waiter(), chooser());
    shop.items = { { "tea", "kitchen" }, { "Milk", "table" } };
    shop.known = shop.items;
    robotik::Mission& mission = shop.mission();
    robotik::GoalId const id =
        mission
            .submit(robotik::parseGoal(
                        "(and (now (on ?item ?from)) (on ?item door))")
                        .take(),
                    "visitor")
            .take();
    shop.run(0.5_s);
    ASSERT_EQ(mission.goalState(id), robotik::GoalState::Asking);
    // Somebody moves the milk; the robot sees it.
    shop.items["Milk"] = "kitchen";
    shop.known["Milk"] = "kitchen";
    shop.say("The white one");
    shop.run(3.0_s);
    EXPECT_EQ(mission.goalState(id), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["Milk"], "door");
    EXPECT_EQ(shop.items["tea"], "kitchen");
}

// -----------------------------------------------------------------------------
//! A shop whose robot sees the milk on the table, and knows nothing of the
//! kitchen, where the tea is, until it goes there.
//! @param p_seen False: it sees nothing there either.
static void hideTheKitchen(Shop& p_shop, bool p_seen = true)
{
    p_shop.items = { { "tea", "kitchen" }, { "Milk", "table" } };
    p_shop.known = { { "Milk", "table" } };
    p_shop.blind_at = "kitchen";
    p_shop.on_arrival = [&p_shop, p_seen](std::string const& p_place)
    {
        if (p_place == "kitchen" && p_seen)
        {
            p_shop.blind_at.clear();
            p_shop.known["tea"] = "kitchen";
        }
    };
    p_shop.mission().planning().look("on", "(at {1})");
    p_shop.mission().start();
}

//! "Bring the item of the kitchen to the door."
static constexpr char const* FROM_THE_KITCHEN =
    "(and (now (on ?i kitchen)) (on ?i door))";

// -----------------------------------------------------------------------------
TEST(Look, TheRobotGoesAndSeesBeforeItGivesUp)
{
    Shop shop({}, {}, {}, false);
    hideTheKitchen(shop);
    robotik::Result<void> const done =
        robotik::run(shop.mission(), FROM_THE_KITCHEN, 10.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["tea"], "door");
    EXPECT_EQ(shop.items["Milk"], "table");
    EXPECT_EQ(tries(shop.mission()),
              (Tries{ "look: (at kitchen) reached", "plan reached" }));
}

// -----------------------------------------------------------------------------
TEST(Look, OnceThenThePersonIsAsked)
{
    std::vector<robotik::ScriptedLanguageModel::Exchange> const script = {
        { .heard = "The white one",
          .call = "identify",
          .args = { { "object", "Milk" } } },
        { .heard = "No idea", .does_not_know = true }
    };
    for (bool const knows : { true, false })
    {
        SCOPED_TRACE(knows);
        Shop shop(waiter(), script, {}, false);
        hideTheKitchen(shop, false);
        robotik::Mission& mission = shop.mission();
        robotik::GoalId const id =
            mission
                .submit(robotik::parseGoal(FROM_THE_KITCHEN).take(), "visitor")
                .take();
        shop.run(1.0_s);
        ASSERT_EQ(mission.goalState(id), robotik::GoalState::Asking);
        EXPECT_EQ(shop.trips, (std::vector<std::string>{ "kitchen" }));
        EXPECT_NE(std::ranges::find(shop.words,
                                    "I cannot tell which item you mean. "
                                    "Is it tea or Milk?"),
                  shop.words.end());
        EXPECT_FALSE(mission.choose("")) << "any of them may be wrong";

        shop.say(knows ? "The white one" : "No idea");
        shop.run(3.0_s);
        EXPECT_EQ(mission.goalState(id),
                  knows ? robotik::GoalState::Reached
                        : robotik::GoalState::Failed);
        EXPECT_EQ(shop.items["Milk"], knows ? "door" : "table");
        EXPECT_EQ(shop.items["tea"], "kitchen");
    }
}

// -----------------------------------------------------------------------------
TEST(Look, WithoutAnybodyTheReasonNamesTheObjects)
{
    Shop shop({}, {}, {}, false);
    hideTheKitchen(shop, false);
    robotik::Mission& mission = shop.mission();
    robotik::Result<void> done = robotik::run(mission, FROM_THE_KITCHEN, 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("which object fits: tea, Milk may"),
              std::string::npos)
        << done.error();
    EXPECT_EQ(shop.trips, (std::vector<std::string>{ "kitchen" }));

    // The robot is there already: to go there would show nothing more.
    done = robotik::run(mission, FROM_THE_KITCHEN, 5.0_s);
    EXPECT_FALSE(done);
    EXPECT_EQ(shop.trips.size(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Look, AConditionToStartIsLookedAtToo)
{
    Shop shop({}, {}, {}, false);
    hideTheKitchen(shop);
    robotik::Result<void> const done = robotik::run(
        shop.mission(), "(and (now (on tea kitchen)) (on Milk door))", 10.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.trips.front(), "kitchen");
    EXPECT_EQ(shop.items["Milk"], "door");
}

// -----------------------------------------------------------------------------
TEST(Look, AWrongGoalIsRefusedAtTheStart)
{
    auto const error = [](std::string const& p_predicate, std::string p_goal)
    {
        Shop shop({}, {}, {}, false);
        shop.mission().planning().look(p_predicate, std::move(p_goal));
        try
        {
            shop.mission().start();
        }
        catch (std::exception const& what)
        {
            return std::string(what.what());
        }
        return std::string();
    };
    auto const has = [](std::string const& p_error, char const* p_words)
    {
        EXPECT_NE(p_error.find(p_words), std::string::npos)
            << p_words << " / " << p_error;
    };
    EXPECT_EQ(error("on", "(at {1})"), "");
    has(error("under", "(at {1})"), "look 'under': unknown predicate");
    has(error("on", "(at {0})"), "{0} is a item, not a place");
    has(error("on", "(at {5})"), "look 'on': ");
    has(error("on", "(near {1})"), "unknown predicate");
    has(error("on", "(at {1}"), "look 'on': ");
}

// -----------------------------------------------------------------------------
TEST(Choice, ARecipeServesTheObjectChosen)
{
    robotik::RoleSpec role;
    role.goals =
        robotik::parseGoal("(and (now (on ?i kitchen)) (on ?i table))").take();
    role.recipes = { fromTheKitchen() };
    Shop shop(role);
    shop.known["tea"] = "kitchen";
    EXPECT_EQ(robotik::run(shop.mission(), 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(tries(shop.mission()), (Tries{ "kitchen.bt.yaml reached" }));
}

// -----------------------------------------------------------------------------
TEST(Recipe, ItsCheckMakesNoSkill)
{
    robotik::RoleSpec role = waiter();
    role.recipes = { fromTheKitchen() };
    Shop shop(role, visitor());
    // Six couples of an item and a place are checked, nobody asked for one.
    robotik::SkillScheduler const& skills = shop.mission().skills();
    for (char const* const name :
         { "Look(tea, kitchen)", "Take(tea, kitchen)", "Put(tea, table)" })
    {
        EXPECT_TRUE(skills.serves(name)) << name;
        EXPECT_EQ(skills.find(name), robotik::NO_SKILL) << name;
    }
}

// -----------------------------------------------------------------------------
TEST(Recipe, AWrongOneIsRefusedBeforeTheRun)
{
    auto error = [](std::function<void(robotik::Recipe&)> const& p_change)
    {
        robotik::RoleSpec role = waiter();
        role.recipes = { fromTheKitchen() };
        p_change(role.recipes.front());
        try
        {
            Shop const shop(role, visitor());
        }
        catch (std::exception const& what)
        {
            return std::string(what.what());
        }
        return std::string();
    };
    auto has = [&error](std::function<void(robotik::Recipe&)> const& p_change,
                        std::string const& p_words)
    {
        std::string const text = error(p_change);
        EXPECT_NE(text.find(p_words), std::string::npos)
            << p_words << " / " << text;
    };
    EXPECT_EQ(error([](robotik::Recipe&) {}), "");
    has([](robotik::Recipe& r) { r.achieves = literals({ "(fly ?a)" })[0]; },
        "unknown predicate");
    has([](robotik::Recipe& r) { r.achieves = literals({ "(on ?a)" })[0]; },
        "expects 2");
    has([](robotik::Recipe& r) { r.when = literals({ "(at ?where)" }); },
        "?where is not an argument");
    // The place is never held: the recipe would never start, and why?
    has([](robotik::Recipe& r) { r.when = literals({ "(holding ?place)" }); },
        "?place is a place in the goal, a item here");
    has([](robotik::Recipe& r) { r.behavior_tree = "nowhere.bt.yaml"; },
        "cannot read");
    has([](robotik::Recipe& r)
        { r.behavior_tree = tree("typo.bt.yaml", { "Fly(${item})" }); },
        "no skill has such a name");
    has([](robotik::Recipe& r) { r.grafcet = grafcetToTheKitchen(); },
        "one of");
    has(
        [](robotik::Recipe& r)
        {
            r.behavior_tree.clear();
            r.grafcet = grafcetToTheKitchen();
        },
        "no argument");
    has(
        [](robotik::Recipe& r)
        {
            r.behavior_tree.clear();
            r.achieves = literals({ "(at kitchen)" })[0];
            r.grafcet = grafcetToTheKitchen();
            r.grafcet->success.clear();
        },
        "success condition");
}

// -----------------------------------------------------------------------------
//! A shop where every item belongs on the table.
static robotik::RoleSpec keeper()
{
    robotik::RoleSpec role;
    role.keep = literals({ "(on ?item table)" });
    role.rest = literals({ "(at door)" });
    role.retry = 1.0_s;
    return role;
}

// -----------------------------------------------------------------------------
TEST(Keep, RestoresOneObjectAtATimeTheLeastWorkFirst)
{
    Shop shop(keeper());
    shop.known = { { "tea", "door" }, { "Milk", "kitchen" } };
    shop.items = shop.known;
    shop.run(4.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(shop.items["Milk"], "table");
    std::vector<robotik::Attempt> const made = attempts(shop.mission());
    ASSERT_EQ(made.size(), 2U) << "one plan for each object, not one for all";
    EXPECT_EQ(made[0].goal, "(on tea table)") << "the robot is beside it";
    EXPECT_EQ(shop.robot, "door") << "then it rests";
    EXPECT_EQ(shop.mission().metrics().get("mission.broken"), 0.0);
    EXPECT_EQ(shop.mission().status(), robotik::Status::RUNNING)
        << "what must stay true has no end";

    // Somebody takes the tea back: the robot does it again, by itself.
    shop.items["tea"] = "kitchen";
    shop.known["tea"] = "kitchen";
    shop.run(4.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(shop.agenda().countDone(), 3U);
}

// -----------------------------------------------------------------------------
TEST(Keep, ARequestPassesBeforeTheNextObject)
{
    robotik::RoleSpec role = keeper();
    role.serve = literals({ "(on ?item door)" });
    Shop shop(role,
              { { .heard = "Tea at the door",
                  .call = "achieve_on",
                  .args = { { "item", "tea" } } } });
    shop.known = { { "tea", "table" }, { "Milk", "kitchen" } };
    shop.items = shop.known;
    shop.run(0.05_s);
    shop.say("Tea at the door");
    shop.run(0.05_s);
    EXPECT_FALSE(shop.hasSaid("busy")) << "it only tidies";
    shop.run(1.0_s);
    std::vector<robotik::Attempt> const made = attempts(shop.mission());
    ASSERT_GE(made.size(), 2U);
    EXPECT_EQ(made[0].goal, "(on Milk table)");
    EXPECT_EQ(made[0].result, robotik::Attempt::Result::Reached)
        << "what is started is finished";
    EXPECT_EQ(made[1].goal, "(on tea door)");
}

// -----------------------------------------------------------------------------
TEST(Keep, AnObjectThatCannotBeRestoredDoesNotBlockTheOthers)
{
    Shop shop(keeper());
    // The robot knows that the tea is not on the table, not where it is.
    shop.known = { { "Milk", "kitchen" } };
    shop.run(0.9_s);
    EXPECT_EQ(shop.items["Milk"], "table");
    EXPECT_EQ(std::ranges::count(attempts(shop.mission()),
                                 std::string("(on tea table)"),
                                 &robotik::Attempt::goal),
              1)
        << "tried once, then left for a while";
    EXPECT_EQ(shop.mission().metrics().get("mission.broken"), 1.0);
    // It comes back to it: meanwhile, somebody saw the tea.
    shop.known["tea"] = "kitchen";
    shop.run(4.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Keep, AsksOnceForAnObjectAndStopStopsIt)
{
    Shop shop(keeper(), visitor());
    shop.known = { { "Milk", "table" } };
    shop.items["Milk"] = "table";
    shop.run(1.0_s);
    ASSERT_TRUE(shop.hasSaid("ask_place")) << "where is the tea?";
    shop.say("No idea");
    shop.run(5.0_s);
    EXPECT_EQ(std::ranges::count(shop.said, "ask_place"), 1)
        << "a person who does not know is left in peace";

    shop.known["tea"] = "kitchen";
    shop.say("Stop!");
    shop.run(3.0_s);
    EXPECT_NE(shop.items["tea"], "table") << "stop holds until a request";
}

// -----------------------------------------------------------------------------
TEST(Role, SaysThatItCannotSeeItsWork)
{
    // The robot puts the tea down and its camera is dark: it did the steps,
    // it does not know the result.
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.dialog->narrate = true;
                  p_spec.knowledge.facts = literals({ "(told tea kitchen)" });
              });
    shop.blind_at = "table";
    shop.say("Tea, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_NE(
        std::ranges::find(shop.words, "I did it, but I cannot see the result."),
        shop.words.end());
    EXPECT_EQ(std::ranges::find(shop.words, "It is done."), shop.words.end());
    EXPECT_EQ(shop.mission().metrics().get("mission.unconfirmed"), 1.0);
}

// -----------------------------------------------------------------------------
TEST(Role, WithoutPeopleTheRunEndsWithTheGoals)
{
    auto facts = [](robotik::MissionSpec& p_spec)
    { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); };
    robotik::RoleSpec role;
    role.goals = { literals({ "(on tea table)" }) };
    role.rest = literals({ "(at door)" });
    Shop done(role, {}, facts);
    EXPECT_EQ(robotik::run(done.mission(), 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(done.items["tea"], "table");
    EXPECT_EQ(done.robot, "door");

    // The same run after a reset.
    done.items = { { "tea", "kitchen" } };
    done.known.clear();
    done.mission().reset();
    EXPECT_EQ(robotik::run(done.mission(), 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(done.items["tea"], "table");

    // Nobody to ask: the goal fails.
    Shop stuck(role);
    EXPECT_EQ(robotik::run(stuck.mission(), 5.0_s), robotik::Status::FAILURE);
}

// -----------------------------------------------------------------------------
TEST(Role, AWrongRoleIsRefusedBeforeTheRun)
{
    auto error = [](robotik::RoleSpec p_role)
    {
        try
        {
            Shop const shop(std::move(p_role), visitor());
        }
        catch (std::exception const& what)
        {
            return std::string(what.what());
        }
        return std::string();
    };
    EXPECT_NE(error({ .rest = literals({ "(at moon)" }) }).find("moon"),
              std::string::npos);
    EXPECT_NE(error({ .serve = literals({ "(at ?place)" }) }).find("offer"),
              std::string::npos);
    EXPECT_NE(error({ .serve = literals({ "(on ?item)" }) }).find("expects 2"),
              std::string::npos);
    EXPECT_NE(error({ .serve = literals({ "(on ?item moon)" }) }).find("moon"),
              std::string::npos);
    EXPECT_NE(error({ .serve = literals({ "(on tea ?p)", "(on milk ?p)" }) })
                  .find("once"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Agenda, OrdersDutiesRequestsAndRest)
{
    using Origin = robotik::AgendaGoal::Origin;
    robotik::Agenda agenda({ .goals = { literals({ "(on tea table)" }) },
                             .rest = literals({ "(at door)" }) });
    ASSERT_TRUE(agenda.hasNext());
    ASSERT_TRUE(agenda.add({ .goal = { literals({ "(on milk table)" }) } }));
    EXPECT_EQ(agenda.start().origin, Origin::Duty);
    EXPECT_FALSE(agenda.hasNext()) << "one goal at a time";
    EXPECT_THROW(agenda.start(), std::logic_error);
    agenda.park("told tea");
    EXPECT_FALSE(agenda.hasNext()) << "the person is about to answer";
    agenda.resume();
    robotik::AgendaGoal const& again = agenda.start();
    EXPECT_EQ(again.origin, Origin::Duty)
        << "before the request that came later";
    EXPECT_EQ(again.asked, (std::vector<std::string>{ "told tea" }));
    agenda.end(true);
    EXPECT_EQ(agenda.start().origin, Origin::Request);
    agenda.end(false);
    EXPECT_EQ(agenda.start().origin, Origin::Rest);
    EXPECT_FALSE(agenda.isBusy());
    ASSERT_TRUE(agenda.add({}));
    EXPECT_TRUE(agenda.hasNext()) << "a request interrupts the rest";
    EXPECT_EQ(agenda.start().origin, Origin::Request);
    agenda.end(true);
    EXPECT_EQ(agenda.start().origin, Origin::Rest) << "the rest is still due";
    agenda.end(true);
    EXPECT_TRUE(agenda.isDone());
    EXPECT_EQ(agenda.countDone(), 2U);
    EXPECT_EQ(agenda.countFailed(), 1U);

    for (std::size_t i = 0U; i < robotik::Agenda::MAX_WAITING; ++i)
    {
        EXPECT_TRUE(agenda.add({}));
    }
    EXPECT_FALSE(agenda.add({}));
}

// -----------------------------------------------------------------------------
TEST(Agenda, WhatIsKeptComesAfterTheRequests)
{
    using Origin = robotik::AgendaGoal::Origin;
    robotik::Agenda agenda({ .rest = literals({ "(at door)" }) });
    robotik::AgendaGoal const kept{
        .origin = Origin::Keep, .goal = { literals({ "(on tea table)" }) }
    };
    EXPECT_EQ(agenda.start().origin, Origin::Rest);
    agenda.setKept(kept);
    ASSERT_TRUE(agenda.hasNext()) << "it interrupts the rest";
    ASSERT_TRUE(agenda.add({ .goal = { literals({ "(on milk table)" }) } }));
    EXPECT_EQ(agenda.start().origin, Origin::Request);
    EXPECT_TRUE(agenda.isBusy());
    agenda.end(true);
    EXPECT_EQ(agenda.start().origin, Origin::Keep);
    EXPECT_FALSE(agenda.isBusy()) << "nobody waits for it";
    agenda.stop();
    agenda.setKept(kept);
    EXPECT_FALSE(agenda.hasNext()) << "stop holds";
    ASSERT_TRUE(agenda.add({ .goal = { literals({ "(on milk table)" }) } }));
    agenda.setKept(kept);
    EXPECT_EQ(agenda.start().origin, Origin::Request);
    agenda.end(true);
    EXPECT_EQ(agenda.start().origin, Origin::Keep) << "until somebody asks";
}

// -----------------------------------------------------------------------------
TEST(Role, AnotherPersonDoesNotAnswerInsteadOfTheFirstOne)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              { p_spec.dialog->narrate = true; });
    shop.say("Tea, please", "alice");
    shop.run(1.0_s);
    ASSERT_TRUE(shop.hasSaid("ask_place"));
    ASSERT_EQ(shop.to.back(), "alice");

    // Bob speaks while Alice is asked: his request is his, and comes after.
    shop.say("On the table", "bob");
    shop.run(1.0_s);
    EXPECT_TRUE(shop.agenda().isParked())
        << "Bob did not answer the question of Alice";
    shop.say("In the kitchen", "alice");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    auto const done = std::ranges::find(shop.said, "done");
    ASSERT_NE(done, shop.said.end());
    EXPECT_EQ(shop.to[static_cast<std::size_t>(done - shop.said.begin())],
              "alice")
        << "the one who asked is told";
    auto const next = std::ranges::find(shop.said, "ask_item");
    ASSERT_NE(next, shop.said.end()) << "then the robot turns to Bob";
    EXPECT_EQ(shop.to[static_cast<std::size_t>(next - shop.said.begin())],
              "bob");
}

// -----------------------------------------------------------------------------
TEST(Role, AProgramGivesGoalsAndFollowsThem)
{
    using robotik::GoalState;
    robotik::RoleSpec role;
    role.rest = literals({ "(at door)" });
    Shop shop(role,
              {},
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea kitchen)", "(told milk kitchen)" });
              });
    robotik::Mission& mission = shop.mission();
    robotik::GoalId const tea = mission.submit("(on tea table)").take();
    robotik::GoalId const milk = mission.submit("(on Milk table)").take();
    robotik::GoalId const door = mission.submit("(on tea door)").take();
    EXPECT_EQ(mission.goalState(tea), GoalState::Waiting);
    shop.slow = true;
    shop.run(0.3_s);
    EXPECT_EQ(mission.goalState(tea), GoalState::Running);

    // The goal in progress is dropped with its skills; one that waits too.
    EXPECT_TRUE(mission.cancel(tea));
    EXPECT_TRUE(mission.cancel(door));
    EXPECT_FALSE(mission.cancel(door)) << "it is over";
    EXPECT_FALSE(mission.cancel(99U));
    shop.slow = false;
    shop.run(4.0_s);
    EXPECT_EQ(mission.goalState(tea), GoalState::Cancelled);
    EXPECT_EQ(mission.goalState(door), GoalState::Cancelled);
    EXPECT_EQ(mission.goalState(milk), GoalState::Reached);
    EXPECT_EQ(shop.items["tea"], "kitchen") << "nobody touched it";
    EXPECT_EQ(shop.items["Milk"], "table");
    EXPECT_EQ(shop.agenda().countDone(), 1U);
    EXPECT_EQ(mission.evaluate("(on milk table)").take(), robotik::Truth::True);
    EXPECT_EQ(mission.goalState(99U), std::nullopt);

    EXPECT_NE(mission.submit("(on table tea)").error().find("not a item"),
              std::string::npos);
    EXPECT_NE(mission.submit("(or (at door) (at table))")
                  .error()
                  .find("write a :derived rule"),
              std::string::npos);
    EXPECT_FALSE(mission.evaluate("(flies tea)"));
    for (std::size_t i = 0U; i < robotik::Agenda::MAX_WAITING; ++i)
    {
        EXPECT_TRUE(mission.submit("(on tea door)"));
    }
    EXPECT_FALSE(mission.submit("(on tea door)")) << "too many";
}

// -----------------------------------------------------------------------------
TEST(Role, StopInterruptsAClassicBehaviorTree)
{
    // Without a role: a tree that goes back and forth for ever.
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / "patrol.bt.yaml";
    std::ofstream(file) << R"yaml(
BehaviorTree:
  Repeat:
    child:
      - Sequence:
          children:
            - Action: { name: Go(kitchen) }
            - Action: { name: Go(table) }
)yaml";
    Shop shop({},
              visitor(),
              [&file](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge = {};
                  p_spec.controller.behavior_tree = file;
              });
    shop.run(0.5_s);
    EXPECT_GT(shop.trips.size(), 2U);
    shop.slow = true;
    shop.run(0.2_s);
    shop.say("Stop!");
    shop.run(0.1_s);
    robotik::SkillScheduler const& skills = shop.mission().skills();
    for (char const* const go : { "Go(kitchen)", "Go(table)" })
    {
        EXPECT_NE(skills.state(skills.find(go)), robotik::SkillState::Running);
    }
    shop.slow = false;
    std::size_t const trips = shop.trips.size();
    shop.run(1.0_s);
    EXPECT_EQ(shop.trips.size(), trips)
        << "the tree does not start its skills again";
    shop.mission().resume();
    shop.run(0.5_s);
    EXPECT_GT(shop.trips.size(), trips);
}

// -----------------------------------------------------------------------------
TEST(Role, APauseKeepsTheGoalWithPeopleToo)
{
    Shop shop(waiter(), visitor());
    shop.known["tea"] = "kitchen";
    robotik::GoalId const tea = shop.mission().submit("(on tea table)").take();
    shop.run(0.05_s);
    ASSERT_EQ(shop.mission().goalState(tea), robotik::GoalState::Running);

    shop.mission().pause();
    shop.run(3.0_s);
    std::size_t const trips = shop.trips.size();
    shop.run(1.0_s);
    EXPECT_EQ(shop.trips.size(), trips) << "nothing moves during a pause";
    EXPECT_EQ(shop.mission().goalState(tea), robotik::GoalState::Running);

    shop.mission().resume();
    shop.run(3.0_s);
    EXPECT_EQ(shop.mission().goalState(tea), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Recipe, APauseDoesNotCountInItsTime)
{
    robotik::RoleSpec role;
    role.goals = { literals({ "(at kitchen)" }) };
    role.recipes = { { .achieves = literals({ "(at kitchen)" }).front(),
                       .grafcet = grafcetToTheKitchen(),
                       .exclusive = true,
                       .timeout = 1.0_s } };
    Shop shop(role);
    shop.slow = true;
    shop.run(0.1_s);
    shop.mission().pause();
    shop.run(5.0_s);
    shop.slow = false;
    shop.mission().resume();
    EXPECT_EQ(robotik::run(shop.mission(), 2.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(tries(shop.mission()), (Tries{ "go.grafcet.json reached" }));
}

// -----------------------------------------------------------------------------
TEST(Role, AFactAboutSomethingElseDoesNotChangeThePlan)
{
    Shop shop(waiter(), visitor());
    shop.known["tea"] = "kitchen";
    robotik::GoalId const tea = shop.mission().submit("(on tea table)").take();
    shop.slow = true;
    shop.run(0.1_s);
    auto plans = [&shop] { return attempts(shop.mission()).size(); };
    ASSERT_EQ(plans(), 1U);

    shop.mission().learn({ "told", { "Milk", "kitchen" }, "bob" });
    shop.run(0.1_s);
    EXPECT_EQ(plans(), 1U) << "the milk is not in this plan";

    shop.mission().learn({ "told", { "tea", "table" }, "bob" });
    shop.run(0.1_s);
    EXPECT_EQ(plans(), 2U) << "the tea is";
    shop.mission().learn({ "told", { "tea", "table" }, "alice" });
    shop.run(0.1_s);
    EXPECT_EQ(plans(), 2U) << "the robot knew it";

    shop.slow = false;
    shop.run(4.0_s);
    EXPECT_EQ(shop.mission().goalState(tea), robotik::GoalState::Reached);
}

// -----------------------------------------------------------------------------
TEST(Role, AFactAboutSomethingElseIsNotTheAnswer)
{
    Shop shop(waiter(), visitor());
    shop.say("Tea, please");
    shop.run(1.0_s);
    ASSERT_TRUE(shop.agenda().isParked());

    shop.mission().learn({ "told", { "Milk", "kitchen" }, "bob" });
    shop.run(0.5_s);
    EXPECT_TRUE(shop.agenda().isParked())
        << "the robot still waits for the place of the tea";

    shop.say("In the kitchen");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Role, ACancelledGoalTakesBackItsQuestion)
{
    Shop shop(waiter(), visitor());
    robotik::GoalId const tea = shop.mission().submit("(on tea table)").take();
    shop.run(1.0_s);
    robotik::MissionDialog const& dialog = shop.mission().dialog();
    ASSERT_TRUE(dialog.isWaitingForAnswer());

    EXPECT_TRUE(shop.mission().cancel(tea));
    shop.run(0.5_s);
    EXPECT_FALSE(dialog.isWaitingForAnswer());
    EXPECT_TRUE(dialog.isIdle(shop.mission()));
    EXPECT_TRUE(shop.hasSaid("withdrawn"));

    // The next request is heard as a request, not as the answer.
    shop.known["Milk"] = "kitchen";
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["Milk"], "table");
}

// -----------------------------------------------------------------------------
TEST(Role, ACancelledGoalTakesBackAQuestionNobodyHeard)
{
    // Cancelled in the step that follows the question.
    Shop shop(waiter(), visitor());
    robotik::GoalId const tea = shop.mission().submit("(on tea table)").take();
    for (int i = 0; i < 200 && !shop.agenda().isParked(); ++i)
    {
        robotik::stepMission(shop.mission(), 0.01_s);
    }
    ASSERT_TRUE(shop.agenda().isParked());
    EXPECT_TRUE(shop.mission().cancel(tea));
    shop.run(0.5_s);
    EXPECT_TRUE(shop.mission().dialog().isIdle(shop.mission()));
}

// -----------------------------------------------------------------------------
TEST(Mission, EverythingReadsTheSameBeliefs)
{
    // "told" has no observer: a person says it, or the scenario does.
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    robotik::Mission& mission = shop.mission();
    EXPECT_EQ(mission.requireQuery("believed", { "told", "tea", "kitchen" }),
              1.0);
    EXPECT_EQ(mission.requireQuery("believed", { "told", "Milk", "kitchen" }),
              0.0);
    mission.learn({ "told", { "Milk", "kitchen" }, "bob" });
    EXPECT_EQ(mission.requireQuery("believed", { "told", "Milk", "kitchen" }),
              1.0);
    EXPECT_EQ(mission.evaluate("(told Milk kitchen)").value(),
              robotik::Truth::True);
    shop.blind_at = "door";
    EXPECT_EQ(mission.requireQuery("believed", { "on", "tea", "door" }),
              std::nullopt);
    EXPECT_THROW((void)mission.requireQuery("believed", { "flies", "tea" }),
                 std::invalid_argument);
    EXPECT_THROW((void)mission.requireQuery("believed", { "told", "tea" }),
                 std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(Recipe, AGrafcetReadsWhatWasTold)
{
    // "told" has no observer: a GRAFCET waited for ever for it.
    robotik::RoleSpec role;
    role.goals = { literals({ "(at kitchen)" }) };
    role.recipes = { { .achieves = literals({ "(at kitchen)" }).front(),
                       .grafcet = grafcetToTheKitchen(),
                       .exclusive = true } };
    role.recipes.front().grafcet->success = "X1 . told(Milk,kitchen)";
    Shop shop(role);
    shop.run(1.0_s);
    EXPECT_EQ(shop.robot, "kitchen");
    EXPECT_EQ(tries(shop.mission()), (Tries{ "go.grafcet.json running" }));
    shop.mission().learn({ "told", { "Milk", "kitchen" }, "bob" });
    EXPECT_EQ(robotik::run(shop.mission(), 1.0_s), robotik::Status::SUCCESS);

    role.recipes.front().grafcet->success = "X1 . told(Milk)";
    EXPECT_THROW(Shop{ role }, std::runtime_error) << "one argument is missing";
}

// -----------------------------------------------------------------------------
TEST(Mission, AGoalNeedsNoRole)
{
    // The shortest use: the knowledge, a goal, run.
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    robotik::Mission& mission = shop.mission();
    robotik::GoalId const tea = mission.submit("(on tea table)").take();
    EXPECT_EQ(robotik::run(mission, 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(mission.goalState(tea), robotik::GoalState::Reached);
    EXPECT_EQ(shop.items["tea"], "table");

    // Another one, from where the robot is now.
    EXPECT_TRUE(mission.submit("(on tea door)"));
    EXPECT_EQ(mission.status(), robotik::Status::RUNNING);
    EXPECT_EQ(robotik::run(mission, 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(shop.items["tea"], "door");

    // A skill exists for the objects of the plans, not for the others.
    EXPECT_NE(mission.skills().find("Take(tea, kitchen)"), robotik::NO_SKILL);
    EXPECT_EQ(mission.skills().find("Take(Milk, kitchen)"), robotik::NO_SKILL);
    EXPECT_TRUE(mission.skills().serves("Take(Milk, kitchen)"));
}

// -----------------------------------------------------------------------------
TEST(Mission, StopDoesNotWaitForTheNextDecision)
{
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.controller.decision_period = 1.0_s;
                  p_spec.knowledge.facts = literals({ "(told tea kitchen)" });
              });
    robotik::Mission& mission = shop.mission();
    robotik::SkillScheduler& skills = mission.skills();
    // One that keeps the robot on its feet, and one that a program asked for.
    static bool const FOR_EVER = true;
    auto const add = [&skills](char const* p_name, bool p_cancellable)
    {
        return skills.add({ .name = p_name, .cancellable = p_cancellable },
                          std::make_unique<Act>([](robotik::RobotContext&)
                                                { return true; },
                                                &FOR_EVER));
    };
    robotik::SkillId const balance = add("Balance", false);
    robotik::SkillId const wave = add("Wave", true);
    ASSERT_NE(skills.request(balance), robotik::NO_RUN);
    ASSERT_NE(skills.request(wave), robotik::NO_RUN);

    shop.slow = true;
    robotik::GoalId const tea = mission.submit("(on tea table)").take();
    shop.run(1.5_s);
    robotik::SkillId const go = skills.find("Go(kitchen)");
    ASSERT_NE(go, robotik::NO_SKILL);
    ASSERT_EQ(skills.state(go), robotik::SkillState::Running);

    mission.stop();
    EXPECT_EQ(mission.goalState(tea), robotik::GoalState::Cancelled);
    shop.run(0.05_s); // Far from the next decision.
    EXPECT_NE(skills.state(go), robotik::SkillState::Running);
    EXPECT_NE(skills.state(wave), robotik::SkillState::Running);
    EXPECT_EQ(skills.state(balance), robotik::SkillState::Running);
    shop.slow = false;
    shop.run(3.0_s);
    EXPECT_TRUE(shop.trips.empty());

    // It works again for the next goal.
    EXPECT_TRUE(robotik::run(mission, "(on tea table)", 20.0_s));
}

// ****************************************************************************
//! A skill that lasts until somebody ends it, then needs some time to be safe.
// ****************************************************************************
class Lasting final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        return robotik::Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext&) override
    {
        m_left = 20;
    }

    // -----------------------------------------------------------------------------
    robotik::Status stopping(robotik::RobotContext&, robotik::Seconds) override
    {
        return --m_left > 0 ? robotik::Status::RUNNING
                            : robotik::Status::SUCCESS;
    }

private:

    int m_left = 0;
};

// -----------------------------------------------------------------------------
TEST(Mission, StopSparesASkillThatMustGoOnWhoeverAskedForIt)
{
    // A tree, a GRAFCET, then a plan keeps the robot on its feet.
    enum class By
    {
        Tree,
        Grafcet,
        Plan
    };
    for (By const by : { By::Tree, By::Grafcet, By::Plan })
    {
        for (bool const cancellable : { false, true })
        {
            SCOPED_TRACE(std::to_string(static_cast<int>(by)) +
                         (cancellable ? " cancellable" : ""));
            robotik::RoleSpec role;
            if (by != By::Plan)
            {
                robotik::Recipe recipe{
                    .achieves = literals({ "(at kitchen)" }).front()
                };
                if (by == By::Tree)
                {
                    recipe.behavior_tree =
                        tree("balance.bt.yaml", { "Balance" });
                }
                else
                {
                    recipe.grafcet = grafcetOf("Balance");
                }
                role.recipes = { recipe };
            }
            Shop shop(role, {}, {}, false);
            robotik::Mission& mission = shop.mission();
            robotik::SkillScheduler& skills = mission.skills();
            robotik::SkillId const balance = skills.add<Lasting>(
                { .name = "Balance", .cancellable = cancellable });
            if (by == By::Plan)
            {
                mission.planning().bind("go", { "Balance" });
            }

            ASSERT_TRUE(mission.submit("(at kitchen)"));
            shop.run(0.2_s);
            ASSERT_EQ(skills.state(balance), robotik::SkillState::Running);
            mission.stop();
            EXPECT_EQ(skills.isStopping(), cancellable);
            shop.run(1.0_s);
            EXPECT_EQ(skills.state(balance),
                      cancellable ? robotik::SkillState::Cancelled
                                  : robotik::SkillState::Running);

            // Its author still can: here the program.
            skills.cancelAll(balance);
            shop.run(1.0_s);
            EXPECT_EQ(skills.state(balance), robotik::SkillState::Cancelled);
        }
    }
}

// -----------------------------------------------------------------------------
TEST(Mission, NothingMovesOnceARunIsOver)
{
    Shop shop(
        {},
        {},
        [](robotik::MissionSpec& p_spec)
        { p_spec.controller.decision_period = 1.0_s; },
        false);
    robotik::Mission& mission = shop.mission();
    robotik::SkillScheduler& skills = mission.skills();
    robotik::SkillId const walk = skills.add<Lasting>({ .name = "Walk" });
    robotik::SkillId const wave = skills.add<Lasting>({ .name = "Wave" });
    mission.planning().bind("go", { "Walk" });
    mission.start();
    skills.request(wave);

    // Far from the next decision, and the skill needs time to stop.
    robotik::Result<void> const done =
        robotik::run(mission, "(at kitchen)", 1.5_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("not reached in 1.5 s"), std::string::npos)
        << done.error();
    EXPECT_EQ(skills.state(walk), robotik::SkillState::Cancelled);
    EXPECT_FALSE(skills.isStopping());
    EXPECT_EQ(skills.state(wave), robotik::SkillState::Running)
        << "another program asked for it";

    // The same for a goal dropped by hand.
    robotik::GoalId const again = mission.submit("(at kitchen)").take();
    shop.run(1.5_s);
    ASSERT_EQ(skills.state(walk), robotik::SkillState::Running);
    EXPECT_TRUE(mission.cancel(again));
    EXPECT_TRUE(skills.isStopping());
    shop.run(0.3_s);
    EXPECT_EQ(skills.state(walk), robotik::SkillState::Cancelled);
}

// -----------------------------------------------------------------------------
TEST(Mission, ARunEndsAlthoughTheMissionIsSuspended)
{
    Shop shop({}, {}, {}, false);
    robotik::Mission& mission = shop.mission();
    robotik::SkillScheduler& skills = mission.skills();
    robotik::SkillId const walk = skills.add<Lasting>({ .name = "Walk" });
    mission.planning().bind("go", { "Walk" });
    ASSERT_TRUE(mission.submit("(at kitchen)"));
    shop.run(0.5_s);
    ASSERT_EQ(skills.state(walk), robotik::SkillState::Running);

    // An operator holds the robot: no skill can end, and the call must.
    mission.cancel();
    ASSERT_TRUE(skills.isStopping());
    mission.suspend(true);
    EXPECT_FALSE(robotik::run(mission, "(at kitchen)", 0.5_s));
    EXPECT_TRUE(skills.isStopping()) << "it ends when the operator is done";
    mission.suspend(false);
    shop.run(0.5_s);
    EXPECT_FALSE(skills.isStopping());
    EXPECT_EQ(skills.state(walk), robotik::SkillState::Cancelled);
}

// -----------------------------------------------------------------------------
TEST(Mission, ARunDoesNotWaitForWhatOthersCancelLater)
{
    Shop shop({}, {}, {}, false);
    robotik::Mission& mission = shop.mission();
    robotik::SkillScheduler& skills = mission.skills();
    robotik::SkillId const walk = skills.add<Lasting>({ .name = "Walk" });
    robotik::SkillId const wave = skills.add<Lasting>({ .name = "Wave" });
    mission.planning().bind("go", { "Walk" });
    mission.start();
    skills.request(wave);
    // Another program cancels its own skill while this one ends.
    skills.changed.connect(
        [&](robotik::SkillId p_skill, robotik::SkillState p_state)
        {
            if (p_skill == walk && p_state == robotik::SkillState::Cancelled)
            {
                skills.cancelAll(wave);
            }
        });
    EXPECT_FALSE(robotik::run(mission, "(at kitchen)", 0.5_s));
    EXPECT_EQ(skills.state(walk), robotik::SkillState::Cancelled);
    EXPECT_TRUE(skills.isStopping()) << "the other one still ends";
}

// -----------------------------------------------------------------------------
TEST(Role, AGoalIsTheSameFromARoleAndFromAProgram)
{
    auto const facts = [](robotik::MissionSpec& p_spec)
    { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); };
    for (char const* const text : { "(on ?item table)",
                                    "(on ?Item Table)",
                                    "(exists (?i - item) (on ?i table))" })
    {
        SCOPED_TRACE(text);
        // Written in the role, as a scenario does.
        robotik::RoleSpec role;
        role.goals = robotik::parseGoal(text).take();
        Shop duty(role, {}, facts);
        EXPECT_EQ(robotik::run(duty.mission(), 20.0_s),
                  robotik::Status::SUCCESS);

        // Given by a program.
        Shop asked({}, {}, facts);
        EXPECT_TRUE(robotik::run(asked.mission(), text, 20.0_s));

        for (Shop* const shop : { &duty, &asked })
        {
            EXPECT_EQ(shop->items["tea"], "table");
            ASSERT_EQ(attempts(shop->mission()).size(), 1U);
            robotik::Attempt const last = attempts(shop->mission()).back();
            EXPECT_EQ(last.result, robotik::Attempt::Result::Reached);
            EXPECT_EQ(last.why, "") << "the beliefs show it";
        }
    }

    // The rest is one place, not any place.
    robotik::RoleSpec role = waiter();
    role.rest = literals({ "(at ?p)" });
    try
    {
        Shop const shop(role);
        ADD_FAILURE() << "a rest without a place";
    }
    catch (std::runtime_error const& error)
    {
        EXPECT_NE(std::string(error.what()).find("mission.rest"),
                  std::string::npos)
            << error.what();
    }
}

// -----------------------------------------------------------------------------
TEST(Mission, AFactMayComeBeforeTheFirstGoal)
{
    Shop shop({}, {}, {}, false);
    robotik::Mission& mission = shop.mission();
    mission.learn({ "told", { "tea", "kitchen" }, "bob" });
    EXPECT_EQ(mission.evaluate("(told tea kitchen)").take(),
              robotik::Truth::True);
    EXPECT_TRUE(robotik::run(mission, "(on tea table)", 5.0_s));
    EXPECT_EQ(shop.items["tea"], "table");
}

// -----------------------------------------------------------------------------
TEST(Mission, OneCallReachesAGoalOrSaysWhy)
{
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              { p_spec.knowledge.facts = literals({ "(told tea kitchen)" }); });
    robotik::Mission& mission = shop.mission();
    robotik::Result<void> done = robotik::run(mission, "(on tea table)", 5.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_NE(
        robotik::run(mission, "(on tea sofa)", 5.0_s).error().find("sofa"),
        std::string::npos);

    // Nobody told where the milk is: no plan.
    done = robotik::run(mission, "(on Milk table)", 5.0_s);
    ASSERT_FALSE(done);
    EXPECT_TRUE(done.error().starts_with("(on milk table): ")) << done.error();

    // Too long: the goal is dropped, not left behind.
    shop.slow = true;
    done = robotik::run(mission, "(on tea door)", 0.5_s);
    ASSERT_FALSE(done);
    EXPECT_NE(done.error().find("not reached in 0.5 s"), std::string::npos)
        << done.error();
    EXPECT_FALSE(shop.agenda().isBusy());
}

// -----------------------------------------------------------------------------
TEST(Mission, AGoalMayNameNoObject)
{
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea kitchen)", "(told milk kitchen)" });
              });
    robotik::Mission& mission = shop.mission();

    // Nobody knows that the tea is gone. The robot sees it, plans again, and
    // takes the milk: the goal never said which item.
    shop.items["tea"] = "nowhere";
    robotik::Result<void> const done =
        robotik::run(mission, "(on ?item table)", 20.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["Milk"], "table");
    EXPECT_EQ(mission.evaluate("(on Milk table)").take(), robotik::Truth::True);

    // "The items of the table, to the door": who they are, then where they go.
    auto const there = robotik::parsePattern("(on ?item table)").take();
    std::vector<std::string> moved;
    for (auto const& [item, value] :
         mission.knowledge()->query(there, mission.cellContext()))
    {
        ASSERT_EQ(value, robotik::Truth::True);
        moved.push_back(item.args[0]);
        EXPECT_TRUE(mission.submit("(on " + item.args[0] + " door)"));
    }
    EXPECT_EQ(moved, (std::vector<std::string>{ "milk" }));
    EXPECT_EQ(robotik::run(mission, 20.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(shop.items["Milk"], "door");

    // What does not fit is said before the run.
    auto const why = [&mission](char const* p_goal)
    { return mission.submit(p_goal).error(); };
    EXPECT_NE(why("(exists (?x - place) (on ?x table))").find("not a item"),
              std::string::npos)
        << why("(exists (?x - place) (on ?x table))");
    EXPECT_NE(why("(exists (?x - ghost) (on ?x table))").find("ghost"),
              std::string::npos)
        << why("(exists (?x - ghost) (on ?x table))");
    EXPECT_NE(why("(and (on ?x table) (at ?x))").find("?x"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Mission, AVariableIsOneObjectInTheWholeGoal)
{
    // "An item that comes from the kitchen, on the table": the tea is already
    // on the table, and it does not come from the kitchen.
    Shop shop({},
              {},
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.knowledge.facts =
                      literals({ "(told tea door)", "(told milk kitchen)" });
              });
    shop.items["tea"] = "table";
    shop.known["tea"] = "table";
    robotik::Mission& mission = shop.mission();
    robotik::Result<void> const done = robotik::run(
        mission,
        "(exists (?i - item) (and (told ?i kitchen) (on ?i table)))",
        20.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(shop.items["Milk"], "table");
}

// -----------------------------------------------------------------------------
TEST(Mission, ATreeMayKnowThingsToo)
{
    // The controller is a tree: no goal, but the facts are known and asked.
    std::string places;
    std::filesystem::path const file =
        tree("fetch.bt.yaml", { "Go(kitchen)", "Look(tea, kitchen)" });
    Shop shop({},
              {},
              [&file](robotik::MissionSpec& p_spec)
              {
                  p_spec.controller.behavior_tree = file;
                  p_spec.knowledge.facts = literals({ "(told tea kitchen)" });
              });
    robotik::Mission& mission = shop.mission();
    EXPECT_EQ(mission.evaluate("(on tea kitchen)").take(),
              robotik::Truth::False);
    EXPECT_EQ(robotik::run(mission, 5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(mission.evaluate("(on tea kitchen)").take(),
              robotik::Truth::True);
    EXPECT_EQ(mission.evaluate("(told tea kitchen)").take(),
              robotik::Truth::True);
    EXPECT_NE(mission.submit("(on tea table)").error().find("goal"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Mission, SubmitStartsTheMission)
{
    robotik::RoboticCell team;
    team.addRobot("arm",
                  repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    std::filesystem::path const domain =
        std::filesystem::path(testing::TempDir()) / "robotik_shop.domain.pddl";
    std::ofstream(domain) << SHOP;
    robotik::MissionSpec spec;
    spec.id = "shop";
    spec.knowledge.domain = domain;
    std::vector<robotik::PlanningEntity> const places{ { "door", "place" } };

    // Without observers, bindings nor skills: a message, not a crash; and the
    // mission is not half started afterwards.
    robotik::require(team.activate());
    robotik::Mission mission(team, spec, places);
    robotik::Result<robotik::GoalId> const refused =
        mission.submit("(at door)");
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("at"), std::string::npos) << refused.error();
    EXPECT_THROW(mission.start(), std::logic_error);
    EXPECT_FALSE(mission.submit("(at door)"));

    // With them, the first goal starts it.
    robotik::Mission shop(team, spec, places);
    bool there = false;
    shop.skills().add({ .name = "Go(?place)" },
                      [&there](robotik::Args)
                      {
                          static bool const HELD = false;
                          return std::make_unique<Act>(
                              [&there](robotik::RobotContext&)
                              { return there = true; },
                              &HELD);
                      });
    for (char const* const none : { "free", "holding", "on", "looked" })
    {
        shop.planning().observe(none,
                                [](robotik::CellContext const&, robotik::Args)
                                { return false; });
    }
    shop.planning().observe("at",
                            [&there](robotik::CellContext const&, robotik::Args)
                            { return there; });
    shop.planning().ask("told", "Where is the {0}?");
    shop.planning().bind("go", { "Go({1})" });
    for (char const* const action : { "look", "take", "put" })
    {
        shop.planning().bind(action, { "Stop" });
    }
    robotik::Result<robotik::GoalId> const door = shop.submit("(at door)");
    ASSERT_TRUE(door) << door.error();
}
