// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What the world file says of its objects: (red ?c), (bigger ?a ?b).

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Planning/Resolution.hpp"
#include "RobotIK/Autonomy/Planning/WorldFacts.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! A shelf with three cups; the mug comes from a mesh, without a color.
static std::vector<robotik::PlanningEntity> shelf()
{
    robotik::Vector3m const small(0.05_m, 0.05_m, 0.1_m);
    robotik::Vector3m const large(0.1_m, 0.1_m, 0.1_m);
    using Color = std::array<double, 3>;
    return { { .id = "Cherry",
               .kind = "cup",
               .color = Color{ 0.9, 0.1, 0.1 },
               .size = small },
             { .id = "Sky",
               .kind = "cup",
               .color = Color{ 0.1, 0.2, 0.9 },
               .size = large },
             { .id = "Mug", .kind = "cup" } };
}

// -----------------------------------------------------------------------------
//! @param p_text Predicates and actions of the domain.
static std::filesystem::path domainOf(std::string const& p_text)
{
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / "shelf.domain.pddl";
    std::ofstream(file) << "(define (domain shelf) (:requirements :strips "
                           ":typing) (:types cup) "
                        << p_text << ")";
    return file;
}

// -----------------------------------------------------------------------------
TEST(WorldFacts, AColorHasOneName)
{
    using robotik::colorName;
    EXPECT_EQ(colorName({ 0.9, 0.1, 0.1 }), "red");
    EXPECT_EQ(colorName({ 0.88, 0.29, 0.11 }), "red");
    EXPECT_EQ(colorName({ 1.0, 0.5, 0.0 }), "orange");
    EXPECT_EQ(colorName({ 0.38, 0.25, 0.16 }), "brown");
    EXPECT_EQ(colorName({ 0.9, 0.8, 0.3 }), "yellow");
    EXPECT_EQ(colorName({ 0.5, 0.8, 0.1 }), "green");
    EXPECT_EQ(colorName({ 0.1, 0.8, 0.8 }), "blue");
    EXPECT_EQ(colorName({ 0.1, 0.2, 0.9 }), "blue");
    EXPECT_EQ(colorName({ 0.6, 0.1, 0.9 }), "purple");
    EXPECT_EQ(colorName({ 1.0, 0.4, 0.7 }), "pink");
    EXPECT_EQ(colorName({ 0.05, 0.05, 0.05 }), "black");
    EXPECT_EQ(colorName({ 1.0, 1.0, 1.0 }), "white");
    EXPECT_EQ(colorName({ 0.5, 0.5, 0.5 }), "gray");
}

// -----------------------------------------------------------------------------
TEST(WorldFacts, AGoalMayNameAColorWithoutAnObserver)
{
    robotik::PlanningDomain domain;
    robotik::Beliefs beliefs;
    robotik::CellContext const now{ beliefs };
    robotik::KnowledgeSpec const spec{ .domain = domainOf(
                                           "(:predicates (red ?c - cup) "
                                           "(bigger ?a ?b - cup))") };
    robotik::Knowledge const knowledge(spec, shelf(), domain);
    auto const value = [&](char const* p_literal)
    {
        return knowledge.evaluate(robotik::parseLiteral(p_literal).take(), now);
    };
    EXPECT_EQ(value("(red cherry)"), robotik::Truth::True);
    EXPECT_EQ(value("(red sky)"), robotik::Truth::False);
    EXPECT_EQ(value("(not (red sky))"), robotik::Truth::True);
    EXPECT_EQ(value("(red mug)"), robotik::Truth::Unknown)
        << "a mesh says nothing";
    EXPECT_EQ(value("(bigger sky cherry)"), robotik::Truth::True);
    EXPECT_EQ(value("(bigger cherry sky)"), robotik::Truth::False);
    EXPECT_EQ(value("(bigger sky mug)"), robotik::Truth::Unknown);

    robotik::Goal const goal =
        knowledge
            .complete(robotik::parseGoal("(and (now (red ?c)) (bigger ?c sky))")
                          .take())
            .take();
    robotik::Resolution const found = robotik::resolve(goal, knowledge, now);
    EXPECT_EQ(found.outcome, robotik::Resolution::Outcome::Found);
    EXPECT_EQ(robotik::toString(found.goal), "(bigger Cherry sky)");
    // The planner gets them too.
    std::size_t given = 0U;
    for (auto const& [atom, truth] : knowledge.observe(now))
    {
        given += truth == robotik::Truth::True ? 1U : 0U;
    }
    EXPECT_EQ(given, 2U);
}

// -----------------------------------------------------------------------------
TEST(WorldFacts, WhateverElseGivesThePredicateWins)
{
    robotik::Beliefs beliefs;
    robotik::CellContext const now{ beliefs };
    robotik::Literal const cherry =
        robotik::parseLiteral("(red cherry)").take();
    robotik::KnowledgeSpec spec{ .domain =
                                     domainOf("(:predicates (red ?c - cup))") };
    {
        // A robot that sees the colors.
        robotik::PlanningDomain domain;
        domain.observe("red",
                       [](robotik::CellContext const&, robotik::Args)
                       { return false; });
        EXPECT_EQ(
            robotik::Knowledge(spec, shelf(), domain).evaluate(cherry, now),
            robotik::Truth::False);
    }
    robotik::PlanningDomain const domain;
    spec.facts = { robotik::parseLiteral("(red sky)").take() };
    EXPECT_EQ(robotik::Knowledge(spec, shelf(), domain).evaluate(cherry, now),
              robotik::Truth::False);

    // An action that paints: the file no longer tells, somebody must see it.
    spec.facts.clear();
    spec.domain = domainOf("(:predicates (red ?c - cup)) (:action paint "
                           ":parameters (?c - cup) :effect (red ?c))");
    EXPECT_THROW(robotik::Knowledge(spec, shelf(), domain), std::runtime_error);
    // Another number of arguments is another word.
    spec.domain = domainOf("(:predicates (red ?a ?b - cup))");
    EXPECT_THROW(robotik::Knowledge(spec, shelf(), domain), std::runtime_error);
}

// -----------------------------------------------------------------------------
TEST(WorldFacts, OnlyAWrittenColorIsKnown)
{
    robotik::CellDesc const table =
        robotik::loadWorld(
            repoFile("doc/tutorials/Sorter/worlds/table.world.yaml"),
            testAssets())
            .take();
    for (robotik::EntityDesc const& entity : table.entities)
    {
        EXPECT_EQ(entity.color.has_value(), entity.shape.has_value())
            << entity.id;
        if (entity.id == "red_brick")
        {
            EXPECT_EQ(robotik::colorName(*entity.color), "red");
        }
    }
}
