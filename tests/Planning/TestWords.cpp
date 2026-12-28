// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The words of a domain in C++: what the compiler refuses, and what the start
// of a mission compares with the file.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Autonomy/Planning/Resolution.hpp"
#include "RobotIK/Autonomy/Planning/Words.hpp"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace cafe
{
using Place = robotik::Entity<"place">;
using Item = robotik::Entity<"item">;
using Cup = robotik::Entity<"cup", Item>;
inline constexpr robotik::Predicate<Item, Place> on{ "on" };
inline constexpr robotik::Predicate<Cup> clean{ "clean" };
inline constexpr robotik::Predicate<> open{ "open" };
} // namespace cafe

using cafe::clean;
using cafe::Cup;
using cafe::Item;
using cafe::on;
using cafe::Place;

//! True when this predicate takes these arguments.
template <typename P, typename... Args>
concept Takes =
    requires(P p_predicate, Args... p_args) { p_predicate(p_args...); };

static_assert(Takes<decltype(on), Item, Place>);
static_assert(Takes<decltype(on), Cup, Place>, "a cup is an item");
static_assert(!Takes<decltype(on), Place, Cup>, "the wrong order");
static_assert(!Takes<decltype(on), Cup>, "one argument is missing");
static_assert(!Takes<decltype(on), char const*, Place>, "a text has no type");
static_assert(!Takes<decltype(clean), Item>, "an item may be a plate");

//! The contrary of two facts is not a goal: one of them may be false.
template <typename T>
concept CanBeNegated = requires(T p_value) { !p_value; };
static_assert(CanBeNegated<robotik::Statement>);
static_assert(!CanBeNegated<robotik::Goal>);

// -----------------------------------------------------------------------------
TEST(Words, AGoalInCxxIsTheSameAsItsText)
{
    auto const same = [](robotik::Goal const& p_goal, char const* p_text)
    {
        robotik::Goal const read = robotik::parseGoal(p_text).take();
        EXPECT_EQ(p_goal.literals, read.literals) << p_text;
        EXPECT_EQ(p_goal.now, read.now) << p_text;
        EXPECT_EQ(p_goal.variables, read.variables) << p_text;
        EXPECT_EQ(robotik::toString(p_goal), robotik::toString(read));
    };
    Place const table1{ "table1" };
    Place const table2{ "table2" };
    auto const cup = robotik::any<Cup>("cup");
    same(on(Cup{ "red_cup" }, table1), "(on red_cup table1)");
    same(!on(Cup{ "red_cup" }, table1), "(not (on red_cup table1))");
    same(cafe::open(), "open");
    // A tool of the dialog takes the same objects.
    same(robotik::Launch::achieve(on(cup, table1)).goal,
         "(exists (?cup - cup) (on ?cup table1))");
    same(clean(cup) && on(cup, table1),
         "(exists (?cup - cup) (and (clean ?cup) (on ?cup table1)))");
    same(now(on(cup, table2) && clean(cup)) && on(cup, table1),
         "(exists (?cup - cup) (and (now (on ?cup table2) (clean ?cup)) "
         "(on ?cup table1)))");
    same(now(on(cup, table2)) && !on(cup, table2),
         "(exists (?cup - cup) (and (now (on ?cup table2)) "
         "(not (on ?cup table2))))");
}

// ****************************************************************************
//! A small cafe, whose facts the test gives.
// ****************************************************************************
class Cafe
{
public:

    // -----------------------------------------------------------------------------
    explicit Cafe(std::vector<char const*> const& p_facts = {},
                  char const* p_types = "place plate cup - item")
    {
        std::filesystem::path const file =
            std::filesystem::path(testing::TempDir()) / "words.domain.pddl";
        std::ofstream(file)
            << "(define (domain cafe) (:requirements :strips :typing)\n"
            << "  (:types item " << p_types << ")\n"
            << R"(  (:predicates (on ?i - item ?p - place) (clean ?c - cup)
               (near ?i ?j - item) (open))))";
        for (char const* const name : { "on", "clean", "near", "open" })
        {
            domain.ask(name, "?");
        }
        robotik::KnowledgeSpec spec{ .domain = file };
        for (char const* const fact : p_facts)
        {
            spec.facts.push_back(robotik::parseLiteral(fact).take());
        }
        m_spec = std::move(spec);
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Knowledge open() const
    {
        std::vector<robotik::PlanningEntity> const world = {
            { "Table1", "place" }, { "Table2", "place" }, { "Red", "cup" },
            { "Blue", "cup" },     { "Green", "cup" },    { "Dish", "plate" },
            { "Book", "item" }
        };
        return { m_spec, world, domain };
    }

    // -----------------------------------------------------------------------------
    //! @return Why the mission does not start, or empty.
    [[nodiscard]] std::string error() const
    {
        try
        {
            (void)open();
        }
        catch (std::runtime_error const& error)
        {
            return error.what();
        }
        return {};
    }

    robotik::PlanningDomain domain;
    robotik::Beliefs beliefs;
    robotik::CellContext now{ beliefs };

private:

    robotik::KnowledgeSpec m_spec;
};

// -----------------------------------------------------------------------------
TEST(Words, TheFileAndCxxAreComparedAtTheStart)
{
    auto const has = [](std::string const& p_text, char const* p_words)
    {
        EXPECT_NE(p_text.find(p_words), std::string::npos)
            << p_words << " / " << p_text;
    };
    Cafe good;
    good.domain.expect(on, clean, cafe::open);
    EXPECT_EQ(good.error(), "");

    // A name that the domain lost, or never had.
    Cafe typo;
    typo.domain.expect(robotik::Predicate<Cup>{ "cleen" });
    has(typo.error(), "C++ names the predicate (cleen cup)");
    has(typo.error(), "did you mean 'clean'?");

    // Another type, another number of arguments.
    Cafe types;
    types.domain.expect(robotik::Predicate<Cup, Place>{ "on" },
                        robotik::Predicate<Item>{ "near" });
    has(types.error(),
        "C++ says (on cup place) with these types, and this domain "
        "(on item place)");
    has(types.error(), "C++ says (near item)");

    // The cup of this domain is no longer an item.
    Cafe parents({}, "place cup plate - object");
    parents.domain.expect(clean);
    has(parents.error(), "C++ says that a cup is a item");
}

// -----------------------------------------------------------------------------
TEST(Words, FindsEveryObjectThatFitsADescription)
{
    Cafe const cafe({ "(on red table1)",
                      "(on blue table2)",
                      "(on green table2)",
                      "(on dish table2)",
                      "(clean red)",
                      "(clean green)",
                      "(near green book)" });
    robotik::Knowledge const knowledge = cafe.open();
    auto const find = [&](robotik::Goal p_goal)
    {
        return knowledge.query(knowledge.complete(std::move(p_goal)).take(),
                               cafe.now);
    };
    auto const cup = robotik::any<Cup>("Cup");
    auto const item = robotik::any<Item>("item");
    Place const table2{ "table2" };

    std::vector<std::string> cups;
    for (robotik::Match const& match : find(on(cup, table2)))
    {
        Cup const found = match.of(cup);
        cups.push_back(found.id);
        EXPECT_EQ(match.value, robotik::Truth::True);
    }
    EXPECT_EQ(cups, (std::vector<std::string>{ "Blue", "Green" }))
        << "the dish is no cup; the ids are those of the world";

    // All the facts are about one object.
    ASSERT_EQ(find(clean(cup) && on(cup, table2)).size(), 1U);
    EXPECT_EQ(find(clean(cup) && on(cup, table2)).front().of(cup).id, "Green");
    EXPECT_TRUE(
        find(clean(cup) && !on(cup, table2) && on(cup, Place{ "table2" }))
            .empty());

    // Two objects, linked by a fact.
    constexpr robotik::Predicate<Item, Item> near{ "near" };
    auto const both = find(near(cup, item) && on(cup, table2));
    ASSERT_EQ(both.size(), 1U);
    EXPECT_EQ(both.front().of(cup).id, "Green");
    EXPECT_EQ(both.front().of(item).id, "Book");
    EXPECT_THROW((void)both.front().of(robotik::any<Cup>("other")),
                 std::out_of_range);

    // Without a variable: one answer when it is true.
    EXPECT_EQ(find(on(Cup{ "Red" }, Place{ "table1" })).size(), 1U);
    EXPECT_TRUE(find(on(Cup{ "Red" }, table2)).empty());

    // A variable has one type.
    robotik::Goal const mixed =
        on(robotik::any<Cup>("x"), table2) &&
        on(robotik::any<robotik::Entity<"plate", Item>>("x"), table2);
    EXPECT_NE(knowledge.complete(mixed).error().find("?x is a cup and a plate"),
              std::string::npos)
        << knowledge.complete(mixed).error();
}

// -----------------------------------------------------------------------------
TEST(Words, FindsEachObjectOnceWhateverHelpsToDescribeIt)
{
    Cafe const cafe({ "(on red table1)",
                      "(on blue table2)",
                      "(clean red)",
                      "(clean green)",
                      "(near green book)",
                      "(near green dish)" });
    robotik::Knowledge const knowledge = cafe.open();
    auto const find = [&](char const* p_goal)
    {
        robotik::Goal const goal =
            knowledge.complete(robotik::parseGoal(p_goal).take()).take();
        std::optional<robotik::Parameter> const subject =
            robotik::findSubject(goal);
        std::vector<std::string> found;
        if (subject)
        {
            for (robotik::Match const& match :
                 knowledge.findDescribed(goal, *subject, cafe.now))
            {
                EXPECT_EQ(match.objects.size(), 1U);
                found.push_back(match.objects.at(subject->name));
            }
        }
        return found;
    };
    using Names = std::vector<std::string>;
    // Near two things, and there once.
    EXPECT_EQ(find("(and (now (near ?c ?thing)) (on ?c table1))"),
              (Names{ "Green" }));
    // The place to reach is not a part of the description.
    EXPECT_EQ(find("(and (now (clean ?c)) (on ?c ?place))"),
              (Names{ "Red", "Green" }));
    EXPECT_EQ(find("(and (now (clean ?c)) (on red table2))"), Names{});
}

// -----------------------------------------------------------------------------
TEST(Resolution, GivesOneOfFourAnswersWithoutARobot)
{
    using Outcome = robotik::Resolution::Outcome;
    Cafe cafe;
    // Table2 is out of sight; the red and the blue cups are on table1.
    cafe.domain.clear();
    cafe.domain.observe("on",
                        [](robotik::CellContext const&, robotik::Args p_args)
                        {
                            return p_args[1] == "Table2"
                                       ? robotik::Truth::Unknown
                                       : robotik::truth(p_args[0] == "Red" ||
                                                        p_args[0] == "Blue");
                        });
    cafe.domain.observe("clean",
                        [](robotik::CellContext const&, robotik::Args p_args)
                        { return p_args[0] != "Blue"; });
    for (char const* const name : { "near", "open" })
    {
        cafe.domain.observe(name,
                            [](robotik::CellContext const&, robotik::Args)
                            { return false; });
    }
    robotik::Knowledge const knowledge = cafe.open();
    auto const find = [&](char const* p_goal)
    {
        return robotik::resolve(
            knowledge.complete(robotik::parseGoal(p_goal).take()).take(),
            knowledge,
            cafe.now);
    };
    using Names = std::vector<std::string>;

    robotik::Resolution found =
        find("(and (now (on ?c table1) (clean ?c)) (on ?c table2))");
    EXPECT_EQ(found.outcome, Outcome::Found);
    EXPECT_EQ(robotik::toString(found.goal), "(on Red table2)");

    found = find("(and (now (on ?c table1)) (on ?c table2))");
    EXPECT_EQ(found.outcome, Outcome::Several);
    EXPECT_EQ(found.objects, (Names{ "Red", "Blue" }));

    // Not the blue one: it is not clean, wherever it is.
    found = find("(and (now (clean ?c) (on ?c table2)) (on ?c table1))");
    EXPECT_EQ(found.outcome, Outcome::Unknown);
    EXPECT_EQ(found.objects, (Names{ "Red", "Green" }));
    ASSERT_EQ(found.missing.size(), 2U);
    EXPECT_EQ(robotik::toString(found.missing.front()), "(on Red Table2)");

    found = find("(and (now (near ?c book)) (on ?c table1))");
    EXPECT_EQ(found.outcome, Outcome::None);
    EXPECT_EQ(find("(and (now (open)) (on red table1))").outcome,
              Outcome::None);
}
