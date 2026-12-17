// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot feeds a machine. The GRAFCET of the robot loads a part, waits,
// then gives it to the machine; the GRAFCET of the machine waits for the
// part, then works. If the robot waits until the machine works, both wait
// for ever: the check finds it without a run.

#include "main.hpp"

#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/Liveness.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include <filesystem>
#include <fstream>

namespace
{

// A cell with an arm that does nothing: the skills are skills of the cell.
char const* const CELL = R"(
id: liveness_cell
entities:
  - id: arm
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
)";

//! Robot: X0 (Load) -done(Load)-> X1 (Wait) -WAIT-> X2 (Give) -done(Give)-> X0
//! Machine: X0 (Empty) -done(Give)-> X1 (Work) -done(Work)-> X0
char const* const FEED = R"json({
  "revision": 5, "type": "GRAFCET",
  "nets": [{ "name": "Robot",
    "places": [
      { "id": 0, "caption": "Load", "tokens": 1, "x": 0, "y": 0 },
      { "id": 1, "caption": "Wait", "tokens": 0, "x": 0, "y": 100 },
      { "id": 2, "caption": "Give", "tokens": 0, "x": 0, "y": 200 }],
    "transitions": [
      { "id": 0, "caption": "done(Load)", "x": 0, "y": 50 },
      { "id": 1, "caption": "WAIT", "x": 0, "y": 150 },
      { "id": 2, "caption": "done(Give)", "x": 0, "y": 250 }],
    "arcs": [
      { "from": "P0", "to": "T0" }, { "from": "T0", "to": "P1" },
      { "from": "P1", "to": "T1" }, { "from": "T1", "to": "P2" },
      { "from": "P2", "to": "T2" }, { "from": "T2", "to": "P0" }],
    "actions": [
      { "place_id": 0, "qualifier": "N", "name": "Load" },
      { "place_id": 2, "qualifier": "N", "name": "Give" }]
  }, { "name": "Machine",
    "places": [
      { "id": 0, "caption": "Empty", "tokens": 1, "x": 200, "y": 0 },
      { "id": 1, "caption": "Work", "tokens": 0, "x": 200, "y": 100 }],
    "transitions": [
      { "id": 0, "caption": "done(Give)", "x": 200, "y": 50 },
      { "id": 1, "caption": "done(Work)", "x": 200, "y": 150 }],
    "arcs": [
      { "from": "P0", "to": "T0" }, { "from": "T0", "to": "P1" },
      { "from": "P1", "to": "T1" }, { "from": "T1", "to": "P0" }],
    "actions": [
      { "place_id": 1, "qualifier": "N", "name": "Work" }]
  }]
})json";

//! A skill of the cell that succeeds at once.
class Instant final: public robotik::CellSkill
{
public:

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::CellContext&, robotik::Seconds) override
    {
        return robotik::Status::SUCCESS;
    }
};

//! The skills of the GRAFCET: Load and Give use the robot, Give and Work
//! the machine.
class FeedLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView*) override
    {
        robotik::ResourceManager& resources = p_mission.cell().getResources();
        (void)resources.add("robot");
        (void)resources.add("machine");
        robotik::SkillScheduler& skills = p_mission.skills();
        skills.add<Instant>({ .name = "Load", .resources = { resources.require("robot") } });
        skills.add<Instant>({ .name = "Give",
                              .resources = { resources.require("robot"),
                                             resources.require("machine") } });
        skills.add<Instant>({ .name = "Work",
                              .resources = { resources.require("machine") } });
    }
};

// -----------------------------------------------------------------------------
//! The report of the check of the GRAFCET @ref FEED, the robot waiting for
//! @p p_wait.
robotik::LivenessReport check(std::string const& p_wait)
{
    std::string json = FEED;
    json.replace(json.find("WAIT"), 4, p_wait);
    std::filesystem::path const file =
        std::filesystem::temp_directory_path() / "robotik_test_feed.grafcet.json";
    std::ofstream(file) << json;

    robotik::Scenario scenario;
    scenario.mission.id = "liveness_cell";
    scenario.cell = robotik::require(robotik::readWorld(
        robotik::ConfigNode::parse(CELL).take(), ".", testAssets()));
    robotik::GrafcetSpec spec;
    spec.file = file;
    scenario.mission.controller.grafcet = spec;
    FeedLogic logic;
    auto opened = robotik::require(
        robotik::StandaloneSimulation::open(std::move(scenario), &logic));
    return robotik::require(robotik::checkLiveness(opened.simulation().mission()));
}

} // namespace

// -----------------------------------------------------------------------------
TEST(Liveness, ARobotWaitingForTheMachineItFeedsBlocks)
{
    // The robot waits until the machine works; the machine waits for the part.
    robotik::LivenessReport const report = check("Machine:X1");
    EXPECT_TRUE(report.complete);
    ASSERT_FALSE(report.blockings.empty());
    std::vector<std::string> const& waits = report.blockings.front().waits;
    EXPECT_EQ(waits,
              (std::vector<std::string>{ "Robot waits in X1 (Wait) for Machine:X1",
                                         "Machine waits in X0 (Empty) for done(Give)" }));
    // From the start: Load runs, then the robot waits.
    EXPECT_EQ(report.blockings.front().trace.size(), 3U);
    EXPECT_FALSE(report.never_fired.empty());
}

// -----------------------------------------------------------------------------
TEST(Liveness, ARobotWaitingForAnEmptyMachineDoesNotBlock)
{
    // Give and Work share the machine, Load and Give the robot: the scheduler
    // gives a skill all its resources at once, so they never block.
    robotik::LivenessReport const report = check("Machine:X0");
    EXPECT_TRUE(report.complete);
    EXPECT_TRUE(report.blockings.empty());
    EXPECT_TRUE(report.never_fired.empty());
    EXPECT_TRUE(report.free_inputs.empty());
    EXPECT_GT(report.situations, 3U);
}

// -----------------------------------------------------------------------------
TEST(Liveness, NeedsAGrafcet)
{
    robotik::Scenario scenario;
    scenario.mission.id = "liveness_cell";
    scenario.cell = robotik::require(robotik::readWorld(
        robotik::ConfigNode::parse(CELL).take(), ".", testAssets()));
    auto opened =
        robotik::require(robotik::StandaloneSimulation::open(std::move(scenario)));
    EXPECT_FALSE(robotik::checkLiveness(opened.simulation().mission()));
}
