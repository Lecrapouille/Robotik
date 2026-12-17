// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A scenario logic has three sides per step: act (robot and beliefs), simulate (the
// world) and observe (the truth, read only). The types keep them apart.

#include "main.hpp"

#include "RobotIK/Simulation/Package/StandaloneMission.hpp"

#include <string>
#include <type_traits>
#include <utility>

// A const mission commands nothing: what observe() gets is read only.
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::SimulatedMission const&>().skills())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::SimulatedMission const&>().cell())>>);
// What simulate() gets is the world only: no skill, no belief.
template <typename T>
concept HasSkills = requires(T& p_value) { p_value.skills(); };
template <typename T>
concept HasBeliefs = requires(T& p_value) { p_value.getBeliefs(); };
static_assert(!HasSkills<robotik::RoboticCell>);
static_assert(!HasBeliefs<robotik::RoboticCell>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::RoboticCell const&>().robot())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::RoboticCell const&>().getDevices())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::RoboticCell const&>().runtime())>>);
static_assert(std::is_same_v<
              decltype(std::declval<robotik::RoboticCell const&>().robots()),
              std::vector<robotik::Robot const*> const&>);
static_assert(std::is_same_v<
              decltype(std::declval<robotik::RoboticCell const&>().runtimes()),
              std::vector<robotik::RobotRuntime const*> const&>);

//! Writes the order of its calls.
class SidesLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        calls += "a";
        last_act = p_context.time;
    }

    // -----------------------------------------------------------------------------
    void simulate(robotik::RoboticCell&, robotik::Seconds) override
    {
        calls += "s";
    }

    // -----------------------------------------------------------------------------
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds) override
    {
        calls += "o";
        last_observe = p_mission.cell().time();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override
    {
        return p_context.time >= robotik::Seconds(0.03)
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

    std::string calls;
    robotik::Seconds last_act{ -1.0 };
    robotik::Seconds last_observe{ -1.0 };
};

// -----------------------------------------------------------------------------
TEST(LogicSides, ActThenSimulateThenObserveAtTheSameTime)
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    robotik::CellDesc description;
    description.entities = { arm };

    SidesLogic logic;
    auto opened = robotik::StandaloneMission::open(std::move(description), {}, &logic);
    ASSERT_TRUE(opened) << opened.error();
    robotik::SimulatedMission& mission = opened.value().mission();

    EXPECT_EQ(mission.run(robotik::Seconds(1.0)), robotik::Status::SUCCESS);
    EXPECT_EQ(logic.calls, "asoasoaso")
        << "one act, simulate, observe per step";
    EXPECT_EQ(logic.last_act, logic.last_observe)
        << "the robot side sees the time after the physics step";
}
