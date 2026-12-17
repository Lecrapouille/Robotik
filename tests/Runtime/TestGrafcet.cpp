// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Grafcet/GrafcetController.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include <filesystem>
#include <fstream>

// A cell with an arm that does nothing: the skills of the GRAFCET are
// skills of the cell.
static char const* const EMPTY_CELL = R"(
id: grafcet_cell
entities:
  - id: arm
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
)";

//! A skill of the cell that gives its answers in turn, one per tick.
class SequenceSkill final: public robotik::CellSkill
{
public:

    // -----------------------------------------------------------------------------
    explicit SequenceSkill(std::vector<robotik::Status> p_answers)
        : m_answers(std::move(p_answers))
    {
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::CellContext&, robotik::Seconds) override
    {
        return m_answers[ticks++ % m_answers.size()];
    }

    std::size_t ticks = 0U;

private:

    std::vector<robotik::Status> m_answers;
};

//! X0 (Work) -done(Work)-> X1 (Check) -failed(Check)-> X2 -1s/X2-> X0 ...
//! X1 -done(Check)-> X3 (end). Check fails once, then succeeds.
static char const* const LOOP = R"json({
  "revision": 5, "type": "GRAFCET",
  "nets": [{ "name": "Cell",
    "places": [
      { "id": 0, "caption": "Work", "tokens": 1, "x": 0, "y": 0 },
      { "id": 1, "caption": "Check", "tokens": 0, "x": 0, "y": 100 },
      { "id": 2, "caption": "Wait", "tokens": 0, "x": 100, "y": 100 },
      { "id": 3, "caption": "End", "tokens": 0, "x": 0, "y": 200 }],
    "transitions": [
      { "id": 0, "caption": "done(Work)", "x": 0, "y": 50 },
      { "id": 1, "caption": "failed(Check)", "x": 50, "y": 100 },
      { "id": 2, "caption": "1s/X2 . Dcy", "x": 100, "y": 50 },
      { "id": 3, "caption": "done(Check)", "x": 0, "y": 150 }],
    "arcs": [
      { "from": "P0", "to": "T0" }, { "from": "T0", "to": "P1" },
      { "from": "P1", "to": "T1" }, { "from": "T1", "to": "P2" },
      { "from": "P2", "to": "T2" }, { "from": "T2", "to": "P0" },
      { "from": "P1", "to": "T3" }, { "from": "T3", "to": "P3" }],
    "actions": [
      { "place_id": 0, "qualifier": "N", "name": "Work" },
      { "place_id": 1, "qualifier": "N", "name": "Check" }]
  }]
})json";

// -----------------------------------------------------------------------------
//! A scenario on @ref EMPTY_CELL, without controller.
static robotik::Scenario emptyCell()
{
    robotik::Scenario scenario;
    scenario.mission.id = "grafcet_cell";
    auto cell = robotik::readWorld(
        robotik::ConfigNode::parse(EMPTY_CELL).take(), ".", testAssets());
    if (!cell)
    {
        ADD_FAILURE() << cell.error();
    }
    scenario.cell = cell.take();
    return scenario;
}

// -----------------------------------------------------------------------------
//! Writes @p p_text in a file of the temporary folder and returns its path.
static std::filesystem::path writeTemp(std::string const& p_name,
                                       std::string const& p_text)
{
    std::filesystem::path const path =
        std::filesystem::temp_directory_path() / p_name;
    std::ofstream(path) << p_text;
    return path;
}

// -----------------------------------------------------------------------------
TEST(Grafcet, StepsRequestSkillsAndRetry)
{
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(emptyCell()));
    robotik::Simulation& simulation = opened.simulation();
    robotik::SimulatedMission& mission = simulation.mission();

    using robotik::Status;
    auto work = std::make_unique<SequenceSkill>(
        std::vector<Status>{ Status::RUNNING, Status::SUCCESS });
    // The check fails once, then succeeds.
    auto check = std::make_unique<SequenceSkill>(
        std::vector<Status>{ Status::FAILURE, Status::SUCCESS });
    SequenceSkill const& checker = *check;
    mission.skills().add(robotik::SkillSpec{ .name = "Work" }, std::move(work));
    mission.skills().add(robotik::SkillSpec{ .name = "Check" }, std::move(check));

    robotik::GrafcetSpec spec;
    spec.file = writeTemp("robotik_test_loop.grafcet.json", LOOP);
    spec.success = "X3";
    spec.inputs["Dcy"] = 1;
    auto grafcet = robotik::require(
        robotik::GrafcetController::load(spec, mission.skills(), mission.planning()));

    robotik::Status status = robotik::Status::RUNNING;
    bool waited = false;
    for (int i = 0; i < 400 && status == robotik::Status::RUNNING; ++i)
    {
        status = grafcet->tick(mission.getCellContext());
        waited = waited || grafcet->getActiveSteps() ==
                               std::vector<std::string>{ "Cell:X2" };
        simulation.step(robotik::Seconds(0.01));
    }
    EXPECT_EQ(status, robotik::Status::SUCCESS);
    EXPECT_TRUE(waited);
    EXPECT_EQ(checker.ticks, 2U); // failed once, then succeeded
    EXPECT_EQ(grafcet->getActiveSteps(), std::vector<std::string>{ "Cell:X3" });
    EXPECT_EQ(grafcet->getOperatorInputs(),
              (std::map<std::string, int>{ { "Dcy", 1 } }));
    EXPECT_FALSE(grafcet->setInput("done(Work)", 1)); // not an operator input

    // Back to the start.
    grafcet->reset();
    EXPECT_EQ(grafcet->getActiveSteps(), std::vector<std::string>{ "Cell:X0" });
}

// -----------------------------------------------------------------------------
TEST(Grafcet, LoadRefusesUnknownNames)
{
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(emptyCell()));
    robotik::SimulatedMission& mission = opened.simulation().mission();

    robotik::GrafcetSpec spec;
    spec.file = writeTemp("robotik_test_unknown.grafcet.json", LOOP);
    // No skill Work nor Check in this cell: every unknown name is told.
    auto loaded =
        robotik::GrafcetController::load(spec, mission.skills(), mission.planning());
    ASSERT_FALSE(loaded);
    EXPECT_NE(loaded.error().find("done(Work): unknown skill 'Work'"),
              std::string::npos);
    EXPECT_NE(loaded.error().find("failed(Check): unknown skill 'Check'"),
              std::string::npos);

    // A Petri net that is not a GRAFCET.
    std::string net = LOOP;
    net.replace(net.find("GRAFCET"), 7, "Petri net");
    spec.file = writeTemp("robotik_test_petri.grafcet.json", net);
    loaded = robotik::GrafcetController::load(spec, mission.skills(), mission.planning());
    ASSERT_FALSE(loaded);
    EXPECT_NE(loaded.error().find("not a GRAFCET"), std::string::npos);
}
