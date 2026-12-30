// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A scenario logic has three sides per step: act (robot and beliefs), simulate (the
// world) and observe (the truth, read only). The types keep them apart.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <string>
#include <type_traits>
#include <utility>

// A const simulation commands nothing: what observe() gets is read only.
static_assert(std::is_const_v<std::remove_reference_t<
                  decltype(std::declval<robotik::Mission const&>().skills())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::Simulation const&>().cell())>>);
// What simulate() gets is the world only: no skill, no belief.
template <typename T>
concept HasSkills = requires(T& p_value) { p_value.skills(); };
template <typename T>
concept HasBeliefs = requires(T& p_value) { p_value.beliefs(); };
static_assert(!HasSkills<robotik::SimulatedCell>);
static_assert(!HasBeliefs<robotik::SimulatedCell>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::SimulatedCell const&>().robot())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::SimulatedCell const&>().devices())>>);
static_assert(
    std::is_const_v<std::remove_reference_t<
        decltype(std::declval<robotik::SimulatedCell const&>().runtime())>>);
static_assert(std::is_same_v<
              decltype(std::declval<robotik::SimulatedCell const&>().robots()),
              std::vector<robotik::Robot const*> const&>);
static_assert(std::is_same_v<
              decltype(std::declval<robotik::SimulatedCell const&>().runtimes()),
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
    void simulate(robotik::SimulatedCell&, robotik::Seconds) override
    {
        calls += "s";
    }

    // -----------------------------------------------------------------------------
    void observe(robotik::Simulation const& p_simulation,
                 robotik::Seconds) override
    {
        calls += "o";
        last_observe = p_simulation.cell().time();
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
    robotik::Scenario scenario;
    scenario.cell = std::move(description);
    auto opened = robotik::Simulation::open(std::move(scenario), &logic);
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();

    EXPECT_EQ(robotik::run(simulation, robotik::Seconds(1.0)),
              robotik::Status::SUCCESS);
    EXPECT_EQ(logic.calls, "asoasoaso")
        << "one act, simulate, observe per step";
    EXPECT_EQ(logic.last_act, logic.last_observe)
        << "the robot side sees the time after the physics step";
}

//! Writes the order of the calls that build a run.
class StartLogic final: public robotik::ScenarioLogic
{
public:

    // -------------------------------------------------------------------------
    void setup(robotik::Mission&) override
    {
        calls += "robot ";
    }
    // -------------------------------------------------------------------------
    void setup(robotik::Simulation&) override
    {
        calls += "world ";
    }
    // -------------------------------------------------------------------------
    void reset(robotik::Seed) override
    {
        calls += "reset-robot ";
    }
    // -------------------------------------------------------------------------
    void reset(robotik::Simulation& p_simulation, robotik::Seed) override
    {
        calls += "reset-world ";
        active = p_simulation.cell().isActive();
    }

    std::string calls;
    bool active = false;
};

// -----------------------------------------------------------------------------
TEST(LogicSides, BothSidesAreSetUpAndResetOnceEach)
{
    StartLogic logic;
    robotik::Scenario scenario;
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model =
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    scenario.cell.entities = { arm };
    auto opened = robotik::Simulation::open(std::move(scenario), &logic);
    ASSERT_TRUE(opened) << opened.error();
    EXPECT_EQ(logic.calls, "robot world reset-robot reset-world ");
    EXPECT_TRUE(logic.active) << "the world is there at the first episode";
    logic.calls.clear();
    opened.value()->reset();
    EXPECT_EQ(logic.calls, "reset-robot reset-world ");
}
