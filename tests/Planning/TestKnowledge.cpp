// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What the robot believes, computed from other beliefs: a rule of the PDDL
// domain, a rule in C++, a file of rules in Prolog. Unknown is never false.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/InferenceEngine.hpp"
#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#ifdef ROBOTIK_HAS_PROLOG
#    include "PrologRules.hpp"
#endif

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

using robotik::Truth;

static char const* const ROOM = R"((define (domain room)
  (:requirements :strips :typing :derived-predicates)
  (:types brick animal - toy  box)
  (:predicates (inside ?t - toy ?b - box) (belongs ?t - toy ?b - box)
               (next_to ?a ?b - toy) (linked ?a ?b - toy) (alone ?t - toy)
               (tidy ?t - toy) (room_tidy) (full ?b - box) (only ?t - toy))
  (:derived (tidy ?t - toy)
    (exists (?b - box) (and (inside ?t ?b) (belongs ?t ?b))))
  (:derived (room_tidy) (forall (?t - toy) (tidy ?t)))
  (:derived (alone ?t - toy)
    (forall (?o - toy) (imply (next_to ?t ?o) (= ?t ?o))))
  (:derived (linked ?a ?b - toy)
    (or (next_to ?a ?b)
        (exists (?m - toy) (and (next_to ?a ?m) (linked ?m ?b)))))))";

// ****************************************************************************
//! A room whose facts the test writes.
// ****************************************************************************
class Room
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_rules A file of rules in Prolog, its text; or null.
    explicit Room(char const* p_rules = nullptr,
                  std::vector<char const*> const& p_facts = {})
    {
        for (char const* const name : { "inside", "next_to" })
        {
            domain.observe(
                name,
                [this, name](robotik::CellContext const&, robotik::Args p_args)
                {
                    robotik::Atom atom{ name, {} };
                    for (std::string const& id : p_args)
                    {
                        atom.args.push_back(robotik::lowerCase(id));
                    }
                    auto const value = seen.find(atom);
                    return value == seen.end() ? Truth::False : value->second;
                });
        }
        // The other predicates come from a person, unless a rule gives them.
        for (char const* const name : { "belongs", "full", "only" })
        {
            domain.ask(name, "?");
        }
        std::filesystem::path const folder = testing::TempDir();
        robotik::KnowledgeSpec spec{ .domain = folder / "room.domain.pddl" };
        std::ofstream(spec.domain) << ROOM;
        for (char const* const fact : p_facts)
        {
            spec.facts.push_back(robotik::parseLiteral(fact).take());
        }
        if (p_rules != nullptr)
        {
            spec.rules = { folder / "room.pl" };
            std::ofstream(spec.rules.front()) << p_rules;
        }
        std::vector<robotik::PlanningEntity> const entities{
            { "red", "brick" },
            { "blue", "brick" },
            { "Lion", "animal" },
            { "bricks", "box" },
            { "animals", "box" }
        };
        try
        {
            knowledge =
                std::make_unique<robotik::Knowledge>(spec, entities, domain);
        }
        catch (std::exception const& what)
        {
            error = what.what();
        }
    }

    // -----------------------------------------------------------------------------
    //! Tells that an atom is true, or unknown.
    void see(char const* p_atom, Truth p_value = Truth::True)
    {
        seen[robotik::parseLiteral(p_atom).take().atom] = p_value;
    }

    // -----------------------------------------------------------------------------
    //! @return The value of a literal.
    Truth is(char const* p_literal)
    {
        return knowledge->evaluate(robotik::parseLiteral(p_literal).take(),
                                   context);
    }

    std::map<robotik::Atom, Truth> seen; //!< What the observers say.
    robotik::PlanningDomain domain;
    robotik::Beliefs beliefs;
    robotik::CellContext context{ .beliefs = beliefs };
    std::unique_ptr<robotik::Knowledge> knowledge;
    std::string error; //!< Why the rules are refused.
};

// -----------------------------------------------------------------------------
TEST(Knowledge, ARuleOfTheDomainKeepsWhatIsUnknown)
{
    Room room(nullptr,
              { "(belongs red bricks)",
                "(belongs blue bricks)",
                "(belongs lion animals)" });
    room.see("(inside red bricks)");
    room.see("(inside blue animals)"); // the wrong box
    room.see("(inside Lion animals)", Truth::Unknown);
    EXPECT_EQ(room.is("(tidy red)"), Truth::True);
    EXPECT_EQ(room.is("(tidy blue)"), Truth::False);
    EXPECT_EQ(room.is("(tidy lion)"), Truth::Unknown);
    EXPECT_EQ(room.is("(not (tidy lion))"), Truth::Unknown);
    EXPECT_EQ(room.is("(not (tidy blue))"), Truth::True);
    EXPECT_EQ(room.is("(room_tidy)"), Truth::False) << "one toy is enough";
    room.seen.clear();
    room.see("(inside red bricks)");
    room.see("(inside blue bricks)");
    room.see("(inside Lion animals)", Truth::Unknown);
    EXPECT_EQ(room.is("(room_tidy)"), Truth::Unknown);
    room.see("(inside Lion animals)");
    EXPECT_EQ(room.is("(room_tidy)"), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(Knowledge, ARuleThatCallsItselfEnds)
{
    Room room;
    room.see("(next_to red blue)");
    room.see("(next_to blue red)");
    EXPECT_EQ(room.is("(linked red red)"), Truth::True) << "there and back";
    EXPECT_EQ(room.is("(linked red lion)"), Truth::False);
    room.see("(next_to blue lion)", Truth::Unknown);
    EXPECT_EQ(room.is("(linked red lion)"), Truth::Unknown);
    EXPECT_EQ(room.is("(alone lion)"), Truth::True);
    EXPECT_EQ(room.is("(alone red)"), Truth::False);
}

// -----------------------------------------------------------------------------
TEST(Knowledge, ARuleInCxxReadsTheOthers)
{
    Room room(nullptr, { "(belongs red bricks)" });
    room.domain.derive(
        "full",
        [](robotik::Facts const& p_facts, robotik::Args p_args)
        {
            int count = 0;
            for (std::string const& toy : p_facts.getObjects("toy"))
            {
                count +=
                    p_facts.is("inside", { toy, p_args[0] }) == Truth::True;
            }
            return robotik::truth(count >= 2);
        });
    room.domain.derive("only",
                       [](robotik::Facts const& p_facts, robotik::Args p_args)
                       { return p_facts.is("tidy", { p_args[0] }); });
    room.see("(inside red bricks)");
    EXPECT_EQ(room.is("(full bricks)"), Truth::False);
    EXPECT_EQ(room.is("(only red)"), Truth::True) << "it reads a rule";
    room.see("(inside Lion bricks)");
    EXPECT_EQ(room.is("(full bricks)"), Truth::True);
    EXPECT_TRUE(room.knowledge->canTell("full"));
    EXPECT_TRUE(room.knowledge->isOpaque("full"));
    EXPECT_FALSE(room.knowledge->isOpaque("tidy"));
    EXPECT_FALSE(room.knowledge->canTell("belongs")) << "only told";
}

// -----------------------------------------------------------------------------
TEST(Knowledge, FindsEveryObjectThatFits)
{
    Room room;
    room.see("(inside red bricks)");
    room.see("(inside Lion bricks)", Truth::Unknown);
    auto find = [&room](char const* p_pattern)
    {
        std::string text;
        for (auto const& [atom, value] : room.knowledge->query(
                 robotik::parsePattern(p_pattern).take(), room.context))
        {
            text += toString(atom) + " " + toString(value) + "; ";
        }
        return text;
    };
    EXPECT_EQ(find("(inside ?toy bricks)"),
              "(inside red bricks) true; (inside lion bricks) unknown; ");
    EXPECT_EQ(find("(next_to ?a ?a)"), "");
    EXPECT_EQ(find("(not (next_to ?a ?a))"),
              "(next_to red red) true; (next_to blue blue) true; "
              "(next_to lion lion) true; ");
    EXPECT_EQ(find("(flies ?a)"), "");
}

// -----------------------------------------------------------------------------
TEST(Knowledge, AGoalIsTrueForOneChoiceOfObjects)
{
    Room room;
    auto const goal = [&room](char const* p_text)
    {
        return room.knowledge->complete(robotik::parseGoal(p_text).take())
            .take();
    };
    auto const is = [&](char const* p_text)
    { return room.knowledge->evaluate(goal(p_text), room.context); };

    // The type of a variable is the narrowest one that its predicates give.
    robotik::Goal const any = goal("(and (inside ?t Bricks) (tidy ?t))");
    ASSERT_EQ(any.variables.size(), 1U);
    EXPECT_EQ(robotik::toString(any), "(inside ?t bricks) and (tidy ?t)");
    EXPECT_EQ(robotik::toPddl(any),
              "(exists (?t - " + any.variables[0].type +
                  ") (and (inside ?t bricks) (tidy ?t)))");
    EXPECT_EQ(robotik::toPddl(goal("(exists (?b - brick) (inside ?b bricks))")),
              "(exists (?b - brick) (inside ?b bricks))");

    EXPECT_EQ(is("(inside ?t bricks)"), Truth::False);
    room.see("(inside Lion bricks)");
    EXPECT_EQ(is("(inside ?t bricks)"), Truth::True);
    EXPECT_EQ(is("(exists (?b - brick) (inside ?b bricks))"), Truth::False)
        << "a lion is not a brick";
    room.see("(inside red bricks)", Truth::Unknown);
    EXPECT_EQ(is("(exists (?b - brick) (inside ?b bricks))"), Truth::Unknown);
    // Each literal is true for somebody, and for nobody together.
    room.see("(inside red bricks)", Truth::False);
    room.see("(inside red animals)");
    EXPECT_EQ(is("(and (inside ?t bricks) (inside ?t animals))"), Truth::False);
}

// -----------------------------------------------------------------------------
TEST(Knowledge, ALiteralThatDoesNotFitSaysWhy)
{
    Room const room;
    auto why = [&room](char const* p_text)
    {
        robotik::Result<void> const fits =
            room.knowledge->check(robotik::parsePattern(p_text).take());
        return fits ? std::string() : fits.error();
    };
    EXPECT_EQ(why("(inside ?t bricks)"), "");
    EXPECT_EQ(why("(flies red)"), "unknown predicate");
    EXPECT_EQ(why("(inside red)"), "expects 2 argument(s)");
    EXPECT_EQ(why("(inside red lion)"), "'lion' is a animal, not a box");
    EXPECT_NE(why("(tidy sofa)").find("neither an entity"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Knowledge, RulesNeedAProgramThatReadsThem)
{
    auto const none = robotik::openRules({ "rules.xyz" }, {});
    ASSERT_FALSE(none);
    EXPECT_NE(none.error().find("does not read '.xyz'"), std::string::npos);
    EXPECT_FALSE(robotik::openRules({ "a.xyz", "b.pl" }, {}));
}

#ifdef ROBOTIK_HAS_PROLOG

// -----------------------------------------------------------------------------
TEST(PrologRules, AToyGoesWhereItsKindGoes)
{
    robotik::addPrologRules();
    // One example of each kind is enough: nobody lists every toy.
    Room room("belongs(T, B) :- kind(T, K), kind(O, K), belongs(O, B).",
              { "(belongs red bricks)" });
    ASSERT_EQ(room.error, "");
    EXPECT_EQ(room.is("(belongs blue bricks)"), Truth::True);
    EXPECT_EQ(room.is("(belongs lion animals)"), Truth::False);
    room.see("(inside blue bricks)");
    EXPECT_EQ(room.is("(tidy blue)"), Truth::True)
        << "a rule of the domain reads the one of Prolog";
    // What a person tells counts at once.
    room.beliefs.learn({ "belongs", { "Lion", "animals" } });
    EXPECT_EQ(room.is("(belongs lion animals)"), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(PrologRules, UnknownIsNotFalse)
{
    robotik::addPrologRules();
    Room room(R"(% the last toy of a box
full(B) :- is_a(B, box), forall(is_a(T, toy), inside(T, B)).
only(T) :- inside(T, B), \+ other(T, B).
other(T, B) :- inside(O, B), O \= T.
)");
    ASSERT_EQ(room.error, "");
    room.see("(inside red bricks)");
    room.see("(inside blue bricks)", Truth::Unknown);
    EXPECT_EQ(room.is("(only red)"), Truth::Unknown)
        << "the blue brick may be there";
    EXPECT_EQ(room.is("(full bricks)"), Truth::False) << "the lion is not";
    EXPECT_EQ(room.is("(only lion)"), Truth::False);
    room.see("(inside Lion bricks)");
    EXPECT_EQ(room.is("(full bricks)"), Truth::Unknown);
    EXPECT_EQ(room.is("(only red)"), Truth::False);
    room.see("(inside blue bricks)");
    EXPECT_EQ(room.is("(full bricks)"), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(PrologRules, TwoMissionsDoNotShareTheirFacts)
{
    robotik::addPrologRules();
    char const* const rules = "only(T) :- inside(T, _B).";
    Room one(rules);
    Room two(rules);
    ASSERT_EQ(one.error, "");
    ASSERT_EQ(two.error, "");
    one.see("(inside red bricks)");
    EXPECT_EQ(one.is("(only red)"), Truth::True);
    EXPECT_EQ(two.is("(only red)"), Truth::False);
    EXPECT_EQ(one.is("(only red)"), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(PrologRules, AWrongRuleIsRefusedWithItsLine)
{
    robotik::addPrologRules();
    auto has = [](char const* p_rules, std::string const& p_words)
    {
        std::string const error = Room(p_rules).error;
        EXPECT_NE(error.find(p_words), std::string::npos)
            << p_words << " / " << error;
    };
    has("full(bricks).\nonly(T) :- insid(T, _).",
        "room.pl, line 2: unknown predicate insid/2");
    has("only(T) :- inside(T, B).", "the variable B is used once");
    has("only(T) :- inside(T, _)\nfull(bricks).", "syntax error");
    has(":- shell(ls).", "no directive");
    has("only(T) :- inside(T, _), shell(ls).", "unknown predicate shell/1");
    has("only(T) :- ( inside(T, _) -> true ; fail ).", "no \"->\"");
    has("only(T, T).", "only/2: the predicate of the domain has 1");
    has("inside(red, bricks).", "'inside' has an observer");
    has("kind(red, toy).", "is given");
    has("helper(red).", "no rule defines a predicate of the domain");
}

// -----------------------------------------------------------------------------
TEST(PrologRules, ATooLongRuleEndsAndIsUnknown)
{
    robotik::addPrologRules();
    Room room("only(T) :- is_a(T, toy), between(1, 100000000, N), N < 0.");
    ASSERT_EQ(room.error, "");
    EXPECT_EQ(room.is("(only red)"), Truth::Unknown);
    EXPECT_NE(room.knowledge->getRuleError().find("more than"),
              std::string::npos)
        << room.knowledge->getRuleError();
}

#endif

// -----------------------------------------------------------------------------
TEST(Knowledge, SeveralQuestionsShareTheirWork)
{
    Room room(nullptr,
              { "(belongs red bricks)",
                "(belongs blue bricks)",
                "(belongs lion animals)" });
    int reads = 0;
    robotik::Observer const see = *room.domain.observer("inside");
    room.domain.observe("inside",
                        [&reads, see](robotik::CellContext const& p_context,
                                      robotik::Args p_args)
                        {
                            ++reads;
                            return see(p_context, p_args);
                        });
    room.see("(inside red bricks)");
    room.see("(inside Lion bricks)");
    std::vector<robotik::Literal> questions;
    for (char const* const text : { "(tidy red)",
                                    "(tidy blue)",
                                    "(not (tidy lion))",
                                    "(room_tidy)",
                                    "(tidy red)" })
    {
        questions.push_back(robotik::parsePattern(text).take());
    }
    EXPECT_EQ(room.knowledge->evaluate(questions, room.context),
              (std::vector<Truth>{ Truth::True,
                                   Truth::False,
                                   Truth::True,
                                   Truth::False,
                                   Truth::True }));
    EXPECT_LE(reads, 6) << "3 toys, 2 boxes: each pair is seen once";
}

// -----------------------------------------------------------------------------
TEST(Knowledge, ARuleThatComesBackKeepsNoHalfAnswer)
{
    // red - blue - lion: while "linked blue lion" is computed, "linked red
    // lion" is open, and what depends on it is not known yet.
    Room room;
    room.see("(next_to red blue)");
    room.see("(next_to blue red)");
    room.see("(next_to blue Lion)");
    std::vector<robotik::Literal> questions;
    for (char const* const from : { "red", "blue", "lion" })
    {
        for (char const* const to : { "red", "blue", "lion" })
        {
            questions.push_back({ { "linked", { from, to } } });
        }
    }
    std::vector<Truth> alone;
    for (robotik::Literal const& question : questions)
    {
        alone.push_back(room.knowledge->evaluate(question, room.context));
    }
    EXPECT_EQ(room.knowledge->evaluate(questions, room.context), alone);
    EXPECT_EQ(alone[2], Truth::True) << "red to lion, by blue";
    EXPECT_EQ(alone[6], Truth::False) << "nothing starts from the lion";
}

// -----------------------------------------------------------------------------
TEST(Knowledge, AWrongFileGivesEveryReasonAtOnce)
{
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / "small.domain.pddl";
    std::ofstream(file) << "(define (domain small) (:types cup) "
                           "(:predicates (full ?c - cup) (hot ?c - cup)))";
    robotik::KnowledgeSpec spec{ .domain = file };
    spec.facts = { robotik::parseLiteral("(hot moon)").take() };
    robotik::PlanningDomain domain;
    domain.observe("empty",
                   [](robotik::CellContext const&, robotik::Args)
                   { return true; });
    std::vector<robotik::PlanningEntity> const entities{ { "mug", "cup" } };
    std::string error;
    try
    {
        robotik::Knowledge const wrong(spec, entities, domain);
    }
    catch (std::exception const& what)
    {
        error = what.what();
    }
    for (char const* const reason :
         { "(hot moon)", "'full' has no observer", "observer 'empty'" })
    {
        EXPECT_NE(error.find(reason), std::string::npos)
            << reason << " / " << error;
    }
}
