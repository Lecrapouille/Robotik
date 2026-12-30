// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A factory: cells joined by buffers, run on one clock (Factory.hpp).

#include "main.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Simulation/Package/Factory.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"

#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string_view>
#include <utility>

using namespace robotik::literals;

//! A cell that follows the protocol of the factory: it takes a part when
//! one waits and there is room after it, works on it for a while, then
//! puts it out. It reads the beliefs only.
class WorkerLogic final: public robotik::ScenarioLogic
{
public:

    // -------------------------------------------------------------------------
    explicit WorkerLogic(robotik::Seconds p_cycle) : m_cycle(p_cycle) {}

    // -------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        robotik::Beliefs const& beliefs = p_context.beliefs;
        double const waiting =
            beliefs.recall(robotik::Factory::WAITING).value_or(0.0);
        double const room = beliefs.recall(robotik::Factory::ROOM).value_or(0.0);
        if (!m_busy && waiting >= 1.0)
        {
            m_busy = true;
            m_since = p_context.time;
            ++m_in;
        }
        else if (m_busy && p_context.time - m_since >= m_cycle && room >= 1.0)
        {
            m_busy = false;
            ++m_out;
        }
    }

    // -------------------------------------------------------------------------
    void measure(robotik::Simulation const&,
                 robotik::Metrics& p_metrics) const override
    {
        p_metrics.set(robotik::Factory::PARTS_IN, m_in);
        p_metrics.set(robotik::Factory::PARTS_OUT, m_out);
    }

private:

    robotik::Seconds m_cycle;
    robotik::Seconds m_since{};
    bool m_busy = false;
    double m_in = 0.0;
    double m_out = 0.0;
};

// -----------------------------------------------------------------------------
//! The hello scenario of the tutorial, without its own verdict: a cell.
static robotik::Scenario cellScenario()
{
    robotik::Scenario scenario =
        robotik::loadScenario(
            repoFile("doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml"),
            testAssets())
            .take();
    scenario.assertions.clear();
    scenario.timeout = robotik::Seconds{};
    return scenario;
}

// -----------------------------------------------------------------------------
//! load (0.5 s a part) -> belt (one part, 0.3 s) -> weld (1 s a part).
static robotik::FactoryDesc line()
{
    robotik::FactoryDesc desc;
    desc.id = "line";
    desc.parts = 3U;
    desc.timeout = 20.0_s;
    desc.cells = { { "load", "load.scenario.yaml", 0.5_s },
                   { "weld", "weld.scenario.yaml", 1.0_s } };
    desc.buffers = { { "belt", "load", "weld", 1U, 0.3_s } };
    return desc;
}

// -----------------------------------------------------------------------------
TEST(Factory, StandaloneStationDistinguishesMissingFactsFromZero)
{
    robotik::Beliefs beliefs;
    EXPECT_TRUE(robotik::Factory::hasPart(beliefs));
    EXPECT_TRUE(robotik::Factory::hasRoom(beliefs));

    // An empty input does not prevent releasing a finished part.
    beliefs.remember(robotik::Factory::WAITING, 0.0);
    beliefs.remember(robotik::Factory::ROOM, 1.0);
    EXPECT_FALSE(robotik::Factory::hasPart(beliefs));
    EXPECT_TRUE(robotik::Factory::hasRoom(beliefs));

    // A full output does not remove a part waiting at the input.
    beliefs.remember(robotik::Factory::WAITING, 1.0);
    beliefs.remember(robotik::Factory::ROOM, 0.0);
    EXPECT_TRUE(robotik::Factory::hasPart(beliefs));
    EXPECT_FALSE(robotik::Factory::hasRoom(beliefs));
}

// -----------------------------------------------------------------------------
TEST(Factory, CheckedAndSeenAsAFlowshop)
{
    robotik::FactoryDesc desc = line();
    ASSERT_TRUE(robotik::validate(desc));
    EXPECT_EQ(robotik::lineOf(desc), (std::vector<std::size_t>{ 0U, 1U }));

    // The welding cell is the slowest circuit: 1 s a part. The tour of a
    // pallet is 1.8 s for 3 pallets (two cells, one place on the belt).
    ASSERT_TRUE(robotik::cycleTime(desc));
    EXPECT_DOUBLE_EQ(robotik::cycleTime(desc)->value(), 1.0);
    desc.pallets = 1U;
    EXPECT_DOUBLE_EQ(robotik::cycleTime(desc)->value(), 1.8);
    desc.pallets = 0U;

    // The rows of the flowshop: the cells, and the belt between them.
    robotik::FlowshopTable const rows = robotik::require(robotik::flowshopOf(desc));
    ASSERT_EQ(rows.rows.size(), 3U);
    EXPECT_EQ(rows.rows[1].machine, "belt");
    EXPECT_TRUE(rows.rows[1].buffer);
    EXPECT_DOUBLE_EQ(rows.rows[2].time.value(), 1.0);
    EXPECT_EQ(rows.pallets, 3U);

    // The table that TimedPetriNetEditor opens.
    std::ostringstream table;
    ASSERT_TRUE(robotik::writeFlowshop(desc, table));
    EXPECT_NE(table.str().find("machine\\pallet,parts*3\n"), std::string::npos)
        << table.str();
    EXPECT_NE(table.str().find("load,0.5\nbelt*1,0.3\nweld,1\n"),
              std::string::npos)
        << table.str();

    // A cell without a time: no cycle time, no table.
    desc.cells[1].cycle = robotik::Seconds{};
    EXPECT_FALSE(robotik::cycleTime(desc));
    std::ostringstream none;
    EXPECT_FALSE(robotik::writeFlowshop(desc, none));
}

// -----------------------------------------------------------------------------
TEST(Factory, RefusesWhatIsNotALine)
{
    robotik::FactoryDesc loop = line();
    loop.buffers.push_back({ "back", "weld", "load", 1U, robotik::Seconds{} });
    auto const looped = robotik::validate(loop);
    ASSERT_FALSE(looped);
    EXPECT_NE(looped.error().find("no loop"), std::string::npos)
        << looped.error();

    robotik::FactoryDesc twice = line();
    twice.cells.push_back({ "paint", "paint.scenario.yaml", 1.0_s });
    twice.buffers.push_back({ "shelf", "load", "paint", 1U, robotik::Seconds{} });
    auto const split = robotik::validate(twice);
    ASSERT_FALSE(split);
    EXPECT_NE(split.error().find("already puts its parts"), std::string::npos)
        << split.error();

    robotik::FactoryDesc unknown = line();
    unknown.buffers.front().to = "nobody";
    EXPECT_FALSE(robotik::validate(unknown));

    robotik::FactoryDesc empty = line();
    empty.buffers.front().capacity = 0U;
    EXPECT_FALSE(robotik::validate(empty));
}

// -----------------------------------------------------------------------------
TEST(Factory, MovesThePartsAlongTheLine)
{
    WorkerLogic load(0.5_s);
    WorkerLogic weld(1.0_s);
    std::vector<std::unique_ptr<robotik::Simulation>> cells;
    cells.push_back(robotik::require(
        robotik::Simulation::open(cellScenario(), &load)));
    cells.push_back(robotik::require(
        robotik::Simulation::open(cellScenario(), &weld)));
    robotik::FactoryDesc desc = line();
    desc.assertions.push_back(
        robotik::readAssertion(robotik::ConfigNode("(== factory.produced 3)"))
            .take());
    desc.assertions.push_back(
        robotik::readAssertion(
            robotik::ConfigNode::parse(
                "{ condition: (<= belt.level 1), phase: always }")
                .take())
            .take());
    robotik::Factory factory =
        robotik::require(robotik::Factory::open(std::move(desc), std::move(cells)));

    // The cells see the job and the room of the belt in their beliefs.
    factory.step(0.01_s);
    robotik::Beliefs const& beliefs =
        factory.requireCell("weld").mission().beliefs();
    EXPECT_EQ(beliefs.recall(robotik::Factory::ROOM).value_or(-1.0),
              robotik::Factory::UNLIMITED);

    while (!factory.isFinished())
    {
        factory.step(0.01_s);
    }
    EXPECT_EQ(factory.outcome(), "job done");
    EXPECT_TRUE(factory.isPassed());
    robotik::Metrics const metrics = factory.metrics();
    EXPECT_EQ(metrics.get("factory.produced"), 3.0);
    EXPECT_EQ(metrics.get("factory.started"), 3.0);
    EXPECT_EQ(metrics.get("factory.errors"), 0.0);
    EXPECT_EQ(metrics.get("load.parts_out"), 3.0);
    EXPECT_EQ(metrics.get("factory.cycle"), 1.0);
    // The welding cell sets the pace: about one part a second after the
    // first one reached it.
    EXPECT_GT(factory.time().value(), 3.8);
    EXPECT_LT(factory.time().value(), 5.0);
    // One clock: every cell is at the time of the factory.
    EXPECT_NEAR(factory.requireCell("load").time().value(),
                factory.time().value(),
                1e-9);
    EXPECT_THROW((void)factory.requireCell("paint"), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(Factory, ReadsAFactoryFile)
{
    // A package on disk: the factory names its scenarios from its root.
    std::filesystem::path const root =
        std::filesystem::temp_directory_path() / "robotik-factory-test";
    std::filesystem::create_directories(root / "scenarios");
    std::filesystem::create_directories(root / "factories");
    std::ofstream(root / "plugin.yaml") << "plugin: { id: test }\n";
    std::ofstream(root / "scenarios/load.scenario.yaml") << "scenario: {}\n";
    std::ofstream(root / "scenarios/weld.scenario.yaml") << "scenario: {}\n";
    std::ofstream(root / "factories/line.factory.yaml") << R"(
factory:
  id: line
  parts: 4
  timeout: 60
  cells:
    - { id: load, scenario: scenarios/load.scenario.yaml, cycle: 6 }
    - { id: weld, scenario: scenarios/weld.scenario.yaml, cycle: 9 }
  buffers:
    - { id: belt, from: load, to: weld, capacity: 2, transit: 3 }
  assertions:
    - (== factory.produced 4)
)";
    robotik::FactoryDesc const desc =
        robotik::loadFactory(root / "factories/line.factory.yaml").take();
    EXPECT_EQ(desc.id, "line");
    EXPECT_EQ(desc.parts, 4U);
    ASSERT_EQ(desc.cells.size(), 2U);
    EXPECT_EQ(desc.cells[1].scenario.filename(), "weld.scenario.yaml");
    EXPECT_DOUBLE_EQ(desc.buffers.front().transit.value(), 3.0);
    EXPECT_EQ(desc.assertions.size(), 1U);
    EXPECT_EQ(robotik::fileRole("line.factory.yaml"),
              robotik::FileRole::Factory);

    // A typo is a load error that names the field.
    std::ofstream(root / "factories/bad.factory.yaml")
        << "factory: { id: bad, cells: [ { id: a, scenaro: x } ] }\n";
    auto const bad = robotik::loadFactory(root / "factories/bad.factory.yaml");
    ASSERT_FALSE(bad);
    EXPECT_NE(bad.error().find("scenaro"), std::string::npos) << bad.error();
    std::filesystem::remove_all(root);
}

//! Takes or puts out one part at its first step, whatever the factory says.
class HastyLogic final: public robotik::ScenarioLogic
{
public:

    // -------------------------------------------------------------------------
    //! @param p_name The counter it raises at its first step.
    explicit HastyLogic(std::string_view p_name) : m_name(p_name) {}

    // -------------------------------------------------------------------------
    void act(robotik::RobotContext&, robotik::Seconds) override
    {
        m_done = 1.0;
    }

    // -------------------------------------------------------------------------
    void measure(robotik::Simulation const&,
                 robotik::Metrics& p_metrics) const override
    {
        p_metrics.set(robotik::Factory::PARTS_IN,
                      m_name == robotik::Factory::PARTS_IN ? m_done : 0.0);
        p_metrics.set(robotik::Factory::PARTS_OUT,
                      m_name == robotik::Factory::PARTS_OUT ? m_done : 0.0);
    }

private:

    std::string_view m_name;
    double m_done = 0.0;
};

// -----------------------------------------------------------------------------
TEST(Factory, TheOrderOfTheCellsInTheFileChangesNothing)
{
    // In the same step, one cell puts a part on an empty belt without transit
    // and the other one takes a part that it was not told about.
    for (bool const upstream_first : { true, false })
    {
        SCOPED_TRACE(upstream_first);
        HastyLogic giver(robotik::Factory::PARTS_OUT);
        HastyLogic taker(robotik::Factory::PARTS_IN);
        auto load =
            robotik::require(robotik::Simulation::open(cellScenario(), &giver));
        auto weld =
            robotik::require(robotik::Simulation::open(cellScenario(), &taker));
        robotik::FactoryDesc desc = line();
        desc.buffers.front().transit = robotik::Seconds{};
        std::vector<std::unique_ptr<robotik::Simulation>> cells;
        cells.push_back(std::move(load));
        cells.push_back(std::move(weld));
        if (!upstream_first)
        {
            std::swap(cells[0], cells[1]);
            std::swap(desc.cells[0], desc.cells[1]);
        }
        robotik::Factory factory = robotik::require(
            robotik::Factory::open(std::move(desc), std::move(cells)));
        factory.step(0.01_s);
        EXPECT_EQ(factory.metrics().get("belt.level"), 1.0);
        EXPECT_EQ(factory.metrics().get("factory.errors"), 1.0);
    }
}

// -----------------------------------------------------------------------------
TEST(Factory, ACellThatLeavesTheClockEndsTheFactory)
{
    WorkerLogic load(0.5_s);
    WorkerLogic weld(1.0_s);
    std::vector<std::unique_ptr<robotik::Simulation>> cells;
    cells.push_back(
        robotik::require(robotik::Simulation::open(cellScenario(), &load)));
    cells.push_back(
        robotik::require(robotik::Simulation::open(cellScenario(), &weld)));
    robotik::Factory factory =
        robotik::require(robotik::Factory::open(line(), std::move(cells)));
    for (int i = 0; i < 10; ++i)
    {
        factory.step(0.01_s);
    }
    EXPECT_FALSE(factory.isFinished());

    // Somebody resets one cell alone: its time is not the one of the line.
    factory.requireCell("weld").reset();
    factory.step(0.01_s);
    EXPECT_TRUE(factory.isFinished());
    EXPECT_FALSE(factory.isPassed());
    EXPECT_NE(factory.outcome().find("cell 'weld' left the clock"),
              std::string::npos)
        << factory.outcome();
}
