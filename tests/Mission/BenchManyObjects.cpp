// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace robotik::literals;

static char const* const CAFE = R"(
(define (domain cafe)
  (:requirements :strips :typing :negative-preconditions)
  (:types place cup)
  (:predicates (at ?p - place) (free) (holding ?c - cup)
               (on ?c - cup ?p - place) (clean ?c - cup))
  (:action go
    :parameters (?from ?to - place)
    :precondition (and (at ?from) (not (at ?to)))
    :effect (and (at ?to) (not (at ?from))))
  (:action take
    :parameters (?c - cup ?p - place)
    :precondition (and (at ?p) (on ?c ?p) (free))
    :effect (and (holding ?c) (not (on ?c ?p)) (not (free))))
  (:action put
    :parameters (?c - cup ?p - place)
    :precondition (and (at ?p) (holding ?c))
    :effect (and (on ?c ?p) (free) (not (holding ?c)))))
)";

// ****************************************************************************
//! A skill that does its work at its first tick.
// ****************************************************************************
class AtOnce final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    explicit AtOnce(std::function<void()> p_work) : m_work(std::move(p_work)) {}

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        m_work();
        return robotik::Status::SUCCESS;
    }

private:

    std::function<void()> m_work;
};

// ----------------------------------------------------------------------------
//! @return The time of a function, in milliseconds.
static double milliseconds(std::function<void()> const& p_work)
{
    auto const start = std::chrono::steady_clock::now();
    p_work();
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - start)
        .count();
}

// ----------------------------------------------------------------------------
//! A cafe with twenty places and this number of cups; prints what a goal costs.
static void serve(int p_cups)
{
    std::filesystem::path const domain =
        std::filesystem::path(testing::TempDir()) / "many_cups.domain.pddl";
    std::ofstream(domain) << CAFE;
    std::vector<robotik::PlanningEntity> world;
    std::string robot = "p0";
    std::string held;
    std::map<std::string, std::string> on;
    for (int i = 0; i < 20; ++i)
    {
        world.push_back({ "p" + std::to_string(i), "place" });
    }
    for (int i = 0; i < p_cups; ++i)
    {
        std::string const cup = "c" + std::to_string(i);
        world.push_back({ cup, "cup" });
        on[cup] = "p" + std::to_string(2 + i % 18);
    }

    robotik::RoboticCell team;
    team.addRobot("arm",
                  repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::MissionSpec spec;
    spec.id = "cafe";
    spec.knowledge.domain = domain;
    robotik::require(team.activate());
    robotik::Mission mission(team, spec, world);

    using robotik::Args;
    using robotik::CellContext;
    robotik::PlanningDomain& facts = mission.planning();
    facts.observe("at",
                  [&](CellContext const&, Args p_args)
                  { return robot == p_args[0]; });
    facts.observe("free",
                  [&](CellContext const&, Args) { return held.empty(); });
    facts.observe("holding",
                  [&](CellContext const&, Args p_args)
                  { return held == p_args[0]; });
    facts.observe("clean",
                  [](CellContext const&, Args p_args)
                  { return p_args[0].ends_with('3'); });
    facts.observe("on",
                  [&](CellContext const&, Args p_args)
                  {
                      auto const place = on.find(p_args[0]);
                      return place != on.end() && place->second == p_args[1];
                  });
    auto const add =
        [&mission](char const* p_name, std::function<void(Args)> p_work)
    {
        mission.skills().add({ .name = p_name },
                             [p_work](Args p_args)
                             {
                                 std::vector<std::string> const args(
                                     p_args.begin(), p_args.end());
                                 return std::make_unique<AtOnce>(
                                     [p_work, args] { p_work(args); });
                             });
    };
    add("Go(?from, ?to)", [&](Args p_args) { robot = p_args[1]; });
    add("Take(?cup, ?place)",
        [&](Args p_args)
        {
            held = p_args[0];
            on.erase(held);
        });
    add("Put(?cup, ?place)",
        [&](Args p_args)
        {
            on[p_args[0]] = p_args[1];
            held.clear();
        });

    double const start = milliseconds([&] { mission.start(); });
    int constexpr STEPS = 1000;
    double const idle = milliseconds(
        [&]
        {
            for (int i = 0; i < STEPS; ++i)
            {
                robotik::stepMission(mission, 0.01_s);
            }
        });
    std::cout << "[BENCH] " << p_cups << " cups: start " << start
              << " ms, a step without goal " << idle * 1000.0 / STEPS
              << " us\n";
    for (char const* const text :
         { "(on c5 p1)", "(exists (?c - cup) (and (clean ?c) (on ?c p1)))" })
    {
        robotik::GoalId const goal = mission.submit(text).take();
        // The first step of a goal reads every fact and plans.
        double const plan =
            milliseconds([&] { robotik::stepMission(mission, 0.01_s); });
        double const rest = milliseconds(
            [&]
            {
                EXPECT_EQ(robotik::run(mission, 60.0_s),
                          robotik::Status::SUCCESS);
            });
        EXPECT_EQ(mission.goalState(goal), robotik::GoalState::Reached);
        std::cout << "[BENCH]   " << text << ": plan " << plan
                  << " ms, the rest of the run " << rest << " ms\n";
    }
}

// ----------------------------------------------------------------------------
//! What a goal costs when the world has many objects. Disabled: run it by hand
//! with --gtest_also_run_disabled_tests --gtest_filter='ObjectBench.*'.
TEST(ObjectBench, DISABLED_ManyCups)
{
    for (int const cups : { 10, 100, 1000 })
    {
        serve(cups);
    }
}
