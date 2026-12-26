// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot that reasons, in one C++ program without plugin nor scenario file:
// the program of doc/tutorials/13-a-robot-that-reasons.md. And the pieces it
// is made of: the skills for every object, the observers ready to use.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Simulation/Package/StandaloneMission.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <array>

using namespace robotik::literals;
using robotik::Truth;

// -----------------------------------------------------------------------------
//! What the arm of the tutorial can do and see.
static void sorter(robotik::SimulatedMission& p_mission)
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
static robotik::StandaloneMission table()
{
    robotik::CellDesc cell =
        robotik::loadWorld(
            repoFile("doc/tutorials/Sorter/worlds/table.world.yaml"),
            testAssets())
            .take();
    robotik::SimulatedMissionSpec spec;
    spec.knowledge.domain =
        repoFile("doc/tutorials/Sorter/scenarios/sorter.domain.pddl");
    spec.knowledge.facts = {
        robotik::parseLiteral("(belongs apple fruit_box)").take()
    };
    spec.perception.fidelity = robotik::PerceptionFidelity::Truth;
    return robotik::require(robotik::StandaloneMission::open(
        std::move(cell), std::move(spec), sorter));
}

// -----------------------------------------------------------------------------
TEST(ReasoningRobot, AProgramGivesAGoalAndThePlannerFindsTheSteps)
{
    robotik::StandaloneMission opened = table();
    robotik::SimulatedMission& mission = opened.mission();
    robotik::GoalId const apple = mission.submit("(sorted apple)").take();
    EXPECT_EQ(mission.run(60.0_s), robotik::Status::SUCCESS);
    EXPECT_EQ(mission.getGoalState(apple), robotik::GoalState::Reached);
    EXPECT_EQ(mission.requireQuery("inside", { "apple", "fruit_box" }), 1.0)
        << "the truth agrees";

    // Nobody said where the pear goes, and there is nobody to ask.
    robotik::GoalId const pear = mission.submit("(sorted pear)").take();
    EXPECT_EQ(mission.run(60.0_s), robotik::Status::FAILURE);
    EXPECT_EQ(mission.getGoalState(pear), robotik::GoalState::Failed);

    // Told, it knows.
    mission.learn({ "belongs", { "pear", "fruit_box" }, "me" });
    ASSERT_TRUE(mission.submit("(sorted pear)"));
    EXPECT_EQ(mission.run(60.0_s), robotik::Status::SUCCESS);
}

// -----------------------------------------------------------------------------
TEST(Observers, ReadWhatIsHeldAndWhereThingsAre)
{
    namespace see = robotik::observers;
    robotik::StandaloneMission opened = table();
    robotik::SimulatedMission& mission = opened.mission();
    robotik::CellContext const& now = mission.getCellContext();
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

    robotik::SkillScheduler& skills = mission.skills();
    for (char const* const name :
         { "Hover(apple)", "Reach(apple)", "Grasp(apple)", "Hover(fruit_box)" })
    {
        ASSERT_EQ(mission.run(skills.obtain(name), 10.0_s),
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

    ASSERT_EQ(mission.run(skills.obtain("Release"), 10.0_s),
              robotik::SkillState::Succeeded);
    (void)mission.run(1.0_s);
    EXPECT_EQ(see::isInside(now, apple_in), Truth::True);
    EXPECT_EQ(see::isHandEmpty(now, {}), Truth::True);
}

// -----------------------------------------------------------------------------
TEST(SkillTemplates, OneSkillServesEveryObject)
{
    robotik::StandaloneMission opened = table();
    robotik::SkillScheduler& skills = opened.mission().skills();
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
