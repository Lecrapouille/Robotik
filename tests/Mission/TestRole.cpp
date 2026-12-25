// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot with a role: nobody writes its steps. A small shop without physics
// nor simulator: the skills change the shop at once, the observers read what
// the robot knows of it.

#include "main.hpp"

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RobotTeam.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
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
    explicit Act(std::function<bool()> p_work) : m_work(std::move(p_work)) {}

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_ticks = 0;
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        if (++m_ticks < 2)
        {
            return robotik::Status::RUNNING;
        }
        return m_work() ? robotik::Status::SUCCESS : robotik::Status::FAILURE;
    }

private:

    std::function<bool()> m_work;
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
    explicit Shop(
        robotik::RoleSpec p_role,
        std::vector<robotik::ScriptedLanguageModel::Exchange> p_script = {},
        std::function<void(robotik::MissionSpec&)> const& p_change = {})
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
        spec.controller.planner = robotik::PlannerSpec{};
        spec.controller.planner->domain = domain;
        spec.controller.planner->max_replans = 4U;
        spec.controller.planner->replan_delay = 0.05_s;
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
        m_mission->start();
    }

    // -----------------------------------------------------------------------------
    //! A person says something.
    void say(std::string p_text)
    {
        m_ear->hear(robotik::Microphone::Heard{ .time = m_team.time(),
                                                .speaker = "visitor",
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
            m_team.robot().getActuators().findFirst<robotik::Speaker>();
        robotik::Seconds const end = m_team.time() + p_time;
        while (m_team.time() < end)
        {
            m_mission->step(0.01_s);
            for (robotik::Speaker::Sentence const& sentence : voice->takeSaid())
            {
                said.push_back(sentence.id);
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

    std::string robot = "door";               //!< Where the robot is.
    std::map<std::string, std::string> items{ //!< Where the items are.
                                              { "tea", "kitchen" },
                                              { "Milk", "kitchen" }
    };
    std::map<std::string, std::string> known; //!< Where the robot saw them.
    std::set<std::string> looked;             //!< "tea kitchen": not there.
    std::string held;                         //!< Item carried.
    std::vector<std::string> trips;           //!< Places reached, in order.
    std::vector<std::string> said;            //!< Ids of the sentences.
    std::vector<std::string> words;           //!< Their words.

private:

    // -----------------------------------------------------------------------------
    void addSkills()
    {
        auto add = [this](std::string p_name, std::function<bool()> p_work)
        {
            m_mission->skills().add({ .name = std::move(p_name) },
                                    std::make_unique<Act>(std::move(p_work)));
        };
        for (std::string const place : { "door", "kitchen", "table" })
        {
            add("Go(" + place + ")",
                [this, place]
                {
                    robot = place;
                    trips.push_back(place);
                    return true;
                });
            for (std::string const item : { "tea", "Milk" })
            {
                std::string const args = "(" + item + ", " + place + ")";
                add("Look" + args,
                    [this, item, place]
                    {
                        if (items[item] == place)
                        {
                            known[item] = place;
                            return true;
                        }
                        looked.insert(item + " " + place);
                        return false;
                    });
                add("Take" + args,
                    [this, item]
                    {
                        held = item;
                        items.erase(item);
                        known.erase(item);
                        return true;
                    });
                add("Put" + args,
                    [this, item, place]
                    {
                        held.clear();
                        items[item] = place;
                        known[item] = place;
                        return true;
                    });
            }
        }
    }

    // -----------------------------------------------------------------------------
    void addDomain()
    {
        using robotik::Args;
        using robotik::CellContext;
        using robotik::truth;
        robotik::PlanningDomain& domain = m_mission->planning();
        domain.observe("at",
                       [this](CellContext const&, Args p_args)
                       { return truth(robot == p_args[0]); });
        domain.observe("free",
                       [this](CellContext const&, Args)
                       { return truth(held.empty()); });
        domain.observe("holding",
                       [this](CellContext const&, Args p_args)
                       { return truth(held == p_args[0]); });
        domain.observe("on",
                       [this](CellContext const&, Args p_args)
                       {
                           auto const seen = known.find(p_args[0]);
                           return truth(seen != known.end() &&
                                        seen->second == p_args[1]);
                       });
        domain.observe(
            "looked",
            [this](CellContext const&, Args p_args)
            { return truth(looked.contains(p_args[0] + " " + p_args[1])); });
        domain.bind("go", { "Go({1})" });
        domain.bind("look", { "Look({0}, {1})" });
        domain.bind("take", { "Take({0}, {1})" });
        domain.bind("put", { "Put({0}, {1})" });
        domain.offer("on");
        domain.ask("told",
                   "Where is the {0}?",
                   [this](robotik::Beliefs&, Args p_args)
                   { looked.erase(p_args[0] + " " + p_args[1]); });
    }

    robotik::RobotTeam m_team;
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
    EXPECT_FALSE(shop.mission().getAgenda()->isBusy());

    // Nobody told where the tea is: no plan, so the robot asks. No line of
    // the role says so.
    shop.say("Tea, please");
    shop.run(2.0_s);
    ASSERT_TRUE(shop.hasSaid("ask_place"));
    EXPECT_NE(std::ranges::find(shop.words, "Where is the tea?"),
              shop.words.end());
    EXPECT_TRUE(shop.mission().getAgenda()->isParked());

    shop.say("In the kitchen");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_EQ(shop.trips,
              (std::vector<std::string>{ "kitchen", "table", "door" }));
    robotik::Agenda const& agenda = *shop.mission().getAgenda();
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
    EXPECT_TRUE(shop.looked.contains("tea table"));
    EXPECT_TRUE(shop.hasSaid("failed"));
    EXPECT_EQ(std::ranges::count(shop.said, "ask_place"), 1)
        << "the same question is not asked twice for one goal";
    EXPECT_EQ(shop.robot, "door");
    EXPECT_EQ(shop.mission().getAgenda()->countFailed(), 1U);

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
    EXPECT_FALSE(shop.mission().getAgenda()->isBusy());
    EXPECT_EQ(shop.mission().getAgenda()->countFailed(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Role, APersonWhoLeavesDoesNotBlockTheRobot)
{
    robotik::RoleSpec role = waiter();
    role.patience = 2.0_s;
    Shop shop(role, visitor());
    shop.say("Tea, please");
    shop.run(1.5_s);
    EXPECT_TRUE(shop.mission().getAgenda()->isParked());
    shop.run(2.0_s);
    EXPECT_FALSE(shop.mission().getAgenda()->isBusy());
    EXPECT_TRUE(shop.hasSaid("failed"));
    // The next request starts from a clean form.
    shop.say("The milk is in the kitchen");
    shop.say("Milk, please");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["Milk"], "table");
}

// -----------------------------------------------------------------------------
TEST(Role, RequestsWaitForTheirTurn)
{
    Shop shop(waiter(),
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.controller.planner->facts =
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
    EXPECT_EQ(shop.mission().getAgenda()->countDone(), 2U);
}

// -----------------------------------------------------------------------------
TEST(Role, ARequestInterruptsTheRest)
{
    robotik::RoleSpec role = waiter();
    role.rest = literals({ "(at kitchen)" });
    Shop shop(role,
              visitor(),
              [](robotik::MissionSpec& p_spec)
              {
                  p_spec.controller.planner->facts =
                      literals({ "(told tea kitchen)" });
              });
    ASSERT_FALSE(shop.mission().getAgenda()->isDone())
        << "it has to go to its place";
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
                  p_spec.controller.planner->facts =
                      literals({ "(told tea kitchen)", "(told milk kitchen)" });
              });
    shop.say("Tea, please");
    shop.say("Milk, please");
    shop.run(0.05_s);
    shop.say("Stop!");
    shop.run(2.0_s);
    EXPECT_TRUE(shop.mission().getAgenda()->isDone());
    EXPECT_EQ(shop.items["Milk"], "kitchen");
    EXPECT_TRUE(std::ranges::find(shop.trips, "door") == shop.trips.end())
        << "a robot told to stop does not walk back";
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
              {
                  p_spec.controller.planner->facts =
                      literals({ "(told tea kitchen)" });
              });
    shop.say("Tea!");
    shop.run(3.0_s);
    EXPECT_EQ(shop.items["tea"], "table");
    EXPECT_FALSE(shop.hasSaid("ask_place"));
}

// -----------------------------------------------------------------------------
TEST(Role, WithoutPeopleTheRunEndsWithTheGoals)
{
    auto facts = [](robotik::MissionSpec& p_spec)
    { p_spec.controller.planner->facts = literals({ "(told tea kitchen)" }); };
    robotik::RoleSpec role;
    role.goals = literals({ "(on tea table)" });
    role.rest = literals({ "(at door)" });
    Shop done(role, {}, facts);
    EXPECT_EQ(done.mission().run(5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(done.items["tea"], "table");
    EXPECT_EQ(done.robot, "door");

    // The same run after a reset.
    done.items = { { "tea", "kitchen" } };
    done.known.clear();
    done.mission().reset();
    EXPECT_EQ(done.mission().run(5.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(done.items["tea"], "table");

    // Nobody to ask: the goal fails.
    Shop stuck(role);
    EXPECT_EQ(stuck.mission().run(5.0_s), robotik::Status::FAILURE);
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
    robotik::Agenda agenda({ .goals = literals({ "(on tea table)" }),
                             .rest = literals({ "(at door)" }) });
    ASSERT_TRUE(agenda.hasNext());
    ASSERT_TRUE(agenda.add({ .goal = literals({ "(on milk table)" }) }));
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
