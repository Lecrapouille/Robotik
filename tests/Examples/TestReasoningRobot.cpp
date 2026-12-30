// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot that reasons, in one C++ program without plugin nor scenario file:
// the program of doc/tutorials/13-a-robot-that-reasons.md. And the pieces it
// is made of: the skills for every object, the observers ready to use.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <iterator>

using namespace robotik::literals;
using robotik::Truth;

// -----------------------------------------------------------------------------
//! What the arm of the tutorial can do and see.
static void sorter(robotik::Mission& p_mission)
{
    robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());
    robotik::PlanningDomain& domain = p_mission.planning();
    domain.observe("holding", robotik::observers::isHolding);
    domain.observe("hand_empty", robotik::observers::isHandEmpty);
    domain.observe("in", robotik::observers::isInside);
    domain.bind("pick",
                { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
    domain.bind("place", { "Hover({1})", "Release" });
}

// -----------------------------------------------------------------------------
//! The table of the tutorial, its robot and what it knows.
//! @param p_domain Its domain; empty: the one of the tutorial.
//! @param p_setup What the arm can do and see.
static std::unique_ptr<robotik::Simulation>
table(std::filesystem::path const& p_domain = {},
      void (*p_setup)(robotik::Mission&) = sorter)
{
    robotik::CellDesc cell =
        robotik::loadWorld(
            repoFile("doc/tutorials/Sorter/worlds/table.world.yaml"),
            testAssets())
            .take();
    robotik::MissionSpec spec;
    spec.knowledge.domain =
        p_domain.empty()
            ? std::filesystem::path(
                  repoFile("doc/tutorials/Sorter/scenarios/sorter.domain.pddl"))
            : p_domain;
    spec.knowledge.facts = {
        robotik::parseLiteral("(belongs apple fruit_box)").take()
    };
    spec.perception.fidelity = robotik::PerceptionFidelity::Truth;
    return robotik::require(robotik::Simulation::openWorld(
        std::move(cell), std::move(spec), p_setup));
}

// -----------------------------------------------------------------------------
TEST(ReasoningRobot, AProgramGivesAGoalAndThePlannerFindsTheSteps)
{
    auto opened = table();
    robotik::Simulation& simulation = *opened;
    robotik::Result<void> const apple =
        robotik::run(simulation, "(sorted apple)", 60.0_s);
    EXPECT_TRUE(apple) << apple.error();
    EXPECT_EQ(simulation.requireQuery("inside", { "apple", "fruit_box" }), 1.0)
        << "the truth agrees";

    // Nobody said where the pear goes, and there is nobody to ask.
    EXPECT_FALSE(robotik::run(simulation, "(sorted pear)", 60.0_s));

    // Told, it knows.
    simulation.mission().learn({ "belongs", { "pear", "fruit_box" }, "me" });
    robotik::Result<void> const pear =
        robotik::run(simulation, "(sorted pear)", 60.0_s);
    EXPECT_TRUE(pear) << pear.error();
}

// -----------------------------------------------------------------------------
//! The same robot, its actions written with their skills.
static void sorterWithActions(robotik::Mission& p_mission)
{
    robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());
    robotik::PlanningDomain& domain = p_mission.planning();
    domain.observe("holding", robotik::observers::isHolding);
    domain.observe("hand_empty", robotik::observers::isHandEmpty);
    domain.observe("in", robotik::observers::isInside);
    domain.action(
        { .name = "pick",
          .parameters = "?t - thing",
          .precondition = { "(hand_empty)" },
          .effect = { "(holding ?t)",
                      "(not (hand_empty))",
                      "(forall (?b - box) (not (in ?t ?b)))" },
          .run = { "Hover(?t)", "Reach(?t)", "Grasp(?t)", "Hover(?t)" } });
    domain.action(
        { .name = "place",
          .parameters = "?t - thing ?b - box",
          .precondition = { "(holding ?t)" },
          .effect = { "(in ?t ?b)", "(hand_empty)", "(not (holding ?t))" },
          .run = { "Hover(?b)", "Release" } });
}

// -----------------------------------------------------------------------------
TEST(ReasoningRobot, AnActionMayBeWrittenWithItsSkills)
{
    // The domain of the tutorial without its actions.
    std::ifstream file(
        repoFile("doc/tutorials/Sorter/scenarios/sorter.domain.pddl"));
    std::string words(std::istreambuf_iterator<char>(file), {});
    words.erase(words.find("  (:action pick"));
    std::filesystem::path const domain =
        std::filesystem::path(testing::TempDir()) / "words.domain.pddl";
    std::ofstream(domain) << words << ")\n";

    auto opened = table(domain, sorterWithActions);
    robotik::Simulation& simulation = *opened;
    // Any fruit: only the apple has a known place.
    robotik::Result<void> const done =
        robotik::run(simulation, "(exists (?f - fruit) (sorted ?f))", 60.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(simulation.requireQuery("inside", { "apple", "fruit_box" }), 1.0);
}

//! The words of sorter.domain.pddl that a program uses.
namespace sorting
{
using Thing = robotik::Entity<"thing">;
using Fruit = robotik::Entity<"fruit", Thing>;
using Box = robotik::Entity<"box">;
inline constexpr robotik::Predicate<Thing, Box> in{ "in" };
inline constexpr robotik::Predicate<Thing> sorted{ "sorted" };
} // namespace sorting

// -----------------------------------------------------------------------------
//! The skills of the tutorial, and the words above.
static void sorterWithWords(robotik::Mission& p_mission)
{
    sorter(p_mission);
    p_mission.planning().expect(sorting::in, sorting::sorted);
}

// -----------------------------------------------------------------------------
TEST(ReasoningRobot, AProgramMayWriteItsGoalsWithTypes)
{
    using namespace sorting;
    auto opened = table({}, sorterWithWords);
    robotik::Simulation& simulation = *opened;

    // Any fruit: only the apple has a known place.
    auto const fruit = robotik::any<Fruit>("fruit");
    robotik::Result<void> done =
        robotik::run(simulation, sorted(fruit), 60.0_s);
    ASSERT_TRUE(done) << done.error();

    // Which one was it?
    Box const fruit_box{ "fruit_box" };
    std::vector<std::string> found;
    for (robotik::Match const& match :
         simulation.mission().query(in(fruit, fruit_box)).take())
    {
        found.push_back(match.of(fruit).id);
    }
    EXPECT_EQ(found, (std::vector<std::string>{ "apple" }));
    EXPECT_EQ(
        simulation.mission().evaluate(!in(Fruit{ "apple" }, fruit_box)).take(),
        robotik::Truth::False);

    // The fruit of this box, in the other one: it is chosen by where it is
    // now, and it is no longer there at the end.
    Box const brick_box{ "brick_box" };
    done = robotik::run(
        simulation, now(in(fruit, fruit_box)) && in(fruit, brick_box), 60.0_s);
    EXPECT_TRUE(done) << done.error();
    EXPECT_EQ(simulation.requireQuery("inside", { "apple", "brick_box" }), 1.0);
}

// -----------------------------------------------------------------------------
TEST(Observers, ReadWhatIsHeldAndWhereThingsAre)
{
    namespace see = robotik::observers;
    auto opened = table();
    robotik::Simulation& simulation = *opened;
    robotik::CellContext const& now = simulation.mission().cellContext();
    std::array<std::string, 2> const apple_in{ "apple", "fruit_box" };
    std::array<std::string, 2> const robot_holds{ "robot", "apple" };
    std::array<std::string, 2> const nobody_holds{ "nobody", "apple" };
    std::span<std::string const> const apple = std::span(apple_in).first(1U);
    std::span<std::string const> const robot = std::span(robot_holds).first(1U);

    EXPECT_EQ(see::isHandEmpty(now, {}), Truth::True);
    EXPECT_EQ(see::isHandEmpty(now, robot), Truth::True);
    EXPECT_EQ(see::isHolding(now, apple), Truth::False);
    EXPECT_EQ(see::isInside(now, apple_in), Truth::False);
    EXPECT_EQ(see::isInside(now, nobody_holds), Truth::Unknown)
        << "no belief about it";

    robotik::SkillScheduler& skills = simulation.mission().skills();
    for (char const* const name :
         { "Hover(apple)", "Reach(apple)", "Grasp(apple)", "Hover(fruit_box)" })
    {
        ASSERT_EQ(robotik::run(simulation, skills.obtain(name), 10.0_s),
                  robotik::SkillState::Succeeded)
            << name;
    }
    EXPECT_EQ(see::isHolding(now, apple), Truth::True);
    EXPECT_EQ(see::isHolding(now, robot_holds), Truth::True);
    EXPECT_EQ(see::isHolding(now, nobody_holds), Truth::Unknown);
    EXPECT_EQ(see::isHandEmpty(now, {}), Truth::False);
    EXPECT_EQ(see::isHandEmpty(now, robot), Truth::False);
    EXPECT_EQ(see::isInside(now, apple_in), Truth::False)
        << "above the box, but held";

    ASSERT_EQ(robotik::run(simulation, skills.obtain("Release"), 10.0_s),
              robotik::SkillState::Succeeded);
    (void)robotik::run(simulation, 1.0_s);
    EXPECT_EQ(see::isInside(now, apple_in), Truth::True);
    EXPECT_EQ(see::isHandEmpty(now, {}), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(SkillTemplates, OneSkillServesEveryObject)
{
    auto opened = table();
    robotik::SkillScheduler& skills = opened->mission().skills();
    std::size_t const before = skills.size();
    EXPECT_EQ(skills.find("Grasp(pear)"), robotik::NO_SKILL)
        << "nothing is made until somebody asks";
    EXPECT_TRUE(skills.serves("Grasp(pear)"));
    EXPECT_FALSE(skills.serves("Grasp(pear, apple)"));
    EXPECT_FALSE(skills.serves("Throw(pear)"));
    robotik::SkillId const pear = skills.obtain("Grasp(pear)");
    ASSERT_NE(pear, robotik::NO_SKILL);
    EXPECT_EQ(skills.obtain("Grasp(pear)"), pear) << "made once";
    EXPECT_EQ(skills.size(), before + 1U);
    EXPECT_EQ(skills.description(pear).robot, "robot");
    EXPECT_EQ(skills.obtain("Throw(pear)"), robotik::NO_SKILL);
    auto const none = [](robotik::Args) { return nullptr; };
    EXPECT_THROW(skills.add({ .name = "Grasp(?other)" }, none),
                 std::invalid_argument);
    EXPECT_THROW(skills.add({ .name = "Wave" }, none), std::invalid_argument);

    robotik::SkillCall const call = robotik::parseSkillCall("Put(cup, box)");
    EXPECT_EQ(call.name, "Put");
    EXPECT_EQ(call.args, (std::vector<std::string>{ "cup", "box" }));
}

// -----------------------------------------------------------------------------
TEST(ReasoningRobot, TheCupDoesNotNameTheAskedObjectWhenItTookAnother)
{
    auto opened = table();
    robotik::SkillScheduler& skills = opened->mission().skills();
    // The arm goes to the pear, and something asks for the apple.
    for (char const* const name : { "Hover(pear)", "Reach(pear)" })
    {
        ASSERT_EQ(robotik::run(*opened, skills.obtain(name), 10.0_s),
                  robotik::SkillState::Succeeded)
            << name;
    }
    robotik::SkillId const grasp = skills.obtain("Grasp(apple)");
    EXPECT_EQ(robotik::run(*opened, grasp, 10.0_s),
              robotik::SkillState::Failed);
    EXPECT_EQ(skills.skill(grasp).failure().code, "wrong_object");
    EXPECT_EQ(robotik::heldObject(opened->cell().robot()), "pear");
    // The planner knows what is in the hand: it can still do its job.
    EXPECT_TRUE(robotik::run(*opened, "(sorted apple)", 60.0_s));
}
