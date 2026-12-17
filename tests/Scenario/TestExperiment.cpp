// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Scenario/Experiment.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"
#include "RobotIK/Simulation/Scenario/Trajectory.hpp"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <sstream>

// -----------------------------------------------------------------------------
//! The experiment case with this id.
static robotik::ExperimentCase const&
find(robotik::Experiment const& p_experiment, std::string const& p_id)
{
    for (robotik::ExperimentCase const& item : p_experiment.cases)
    {
        if (item.id == p_id)
        {
            return item;
        }
    }
    throw std::invalid_argument(p_id);
}

// -----------------------------------------------------------------------------
//! Writes @p_text in experiments/ of a throwaway package.
static std::filesystem::path write(std::string const& p_name,
                                   std::string const& p_text)
{
    std::filesystem::path const package =
        std::filesystem::temp_directory_path() / "robotik_package";
    std::filesystem::create_directories(package / "experiments");
    std::ofstream(package / "plugin.yaml") << "plugin: { id: test }\n";
    std::filesystem::path const path = package / "experiments" / p_name;
    std::ofstream(path) << p_text;
    return path;
}

// -----------------------------------------------------------------------------
TEST(Experiment, ReadsCasesSeedsAndEvaluation)
{
    std::filesystem::path const file =
        repoFile("demos/Painter/experiments/painter.experiment.yaml");
    EXPECT_TRUE(robotik::isExperiment(file));
    EXPECT_FALSE(robotik::isExperiment(
        repoFile("demos/Painter/scenarios/painter.scenario.yaml")));
    robotik::Experiment const experiment = robotik::loadExperiment(file).take();
    EXPECT_EQ(experiment.id, "painter_experiment");
    EXPECT_EQ(experiment.seeds, (std::vector<std::uint64_t>{ 7U, 8U }));
    ASSERT_EQ(experiment.cases.size(), 3U);
    EXPECT_EQ(experiment.cases[1].overrides.size(), 2U);
    EXPECT_EQ(experiment.metrics.size(), 6U);
}

// -----------------------------------------------------------------------------
TEST(Experiment, CaseAppliesOverridesFaultsAndAssertions)
{
    robotik::Experiment const painting = robotik::loadExperiment(
        repoFile("demos/Painter/experiments/painter.experiment.yaml")).take();
    robotik::Scenario const slippery =
        robotik::scenarioOf(painting, find(painting, "slippery_floor"), testAssets()).take();
    EXPECT_DOUBLE_EQ(slippery.cell.floor_friction, 0.1);
    EXPECT_DOUBLE_EQ(robotik::findEntity(slippery.cell, "easel")->friction, 0.1);
    // The case does not leak into the next one.
    robotik::Scenario const nominal =
        robotik::scenarioOf(painting, find(painting, "nominal"), testAssets()).take();
    EXPECT_DOUBLE_EQ(nominal.cell.floor_friction, 0.8);

    robotik::Experiment const picking = robotik::loadExperiment(repoFile(
        "demos/PickAndPlace/experiments/pick_and_place.experiment.yaml")).take();
    robotik::Scenario const camera =
        robotik::scenarioOf(picking, find(picking, "camera_down_at_start"), testAssets()).take();
    ASSERT_EQ(camera.mission.faults.size(), 2U);
    EXPECT_TRUE(camera.mission.faults[0].disable);
    EXPECT_DOUBLE_EQ(camera.mission.faults[1].at.value(), 1.5);
    EXPECT_EQ(camera.assertions.size(), 6U);
    EXPECT_EQ(camera.assertions.back().phase, robotik::AssertionPhase::Always);
    robotik::Scenario const wide =
        robotik::scenarioOf(picking, find(picking, "wide_layout"), testAssets()).take();
    EXPECT_DOUBLE_EQ(robotik::findEntity(wide.cell, "red_cube")->randomize[0][1], 0.05);
}

// -----------------------------------------------------------------------------
TEST(Experiment, InvalidFilesAreRefused)
{
    std::filesystem::path const twice = write(
        "robotik_twice.yaml",
        "experiment:\n  id: x\n  cases:\n    - { id: a, scenario: s.yml }\n"
        "    - { id: a, scenario: s.yml }\n");
    EXPECT_FALSE(robotik::loadExperiment(twice));
    std::filesystem::path const empty =
        write("robotik_empty.yaml", "experiment:\n  id: x\n  cases: []\n");
    EXPECT_FALSE(robotik::loadExperiment(empty));
    std::filesystem::path const setup = write(
        "robotik_setup.yaml",
        "experiment:\n  id: x\n  cases:\n    - id: a\n      scenario: s.yml\n"
        "      setup:\n        - reboot: now\n");
    EXPECT_FALSE(robotik::loadExperiment(setup));
}

// -----------------------------------------------------------------------------
//! An experiment of two cases with two seeds and a regressions file.
static robotik::Experiment
regressionExperiment(std::string const& p_regressions)
{
    std::filesystem::path const regressions =
        write("robotik_runs.regressions.yaml", p_regressions);
    std::filesystem::remove(regressions.parent_path() /
                            "missing.regressions.yaml");
    std::filesystem::path const file = write(
        "robotik_runs.experiment.yaml",
        "experiment:\n  id: runs\n  seeds: [1, 2]\n"
        "  regressions: experiments/robotik_runs.regressions.yaml\n"
        "  cases:\n"
        "    - { id: a, scenario: s.scenario.yaml, inputs: { x: 1, y: low } }\n"
        "    - { id: b, scenario: s.scenario.yaml }\n");
    return robotik::loadExperiment(file).take();
}

// -----------------------------------------------------------------------------
TEST(Experiment, PlaysItsRegressionsFirst)
{
    robotik::Experiment const experiment = regressionExperiment(
        "regressions:\n  - { case: a, seed: 7, inputs: { x: \"3\" } }\n");
    EXPECT_EQ(find(experiment, "a").inputs.at("y"), "low");
    std::vector<robotik::ExperimentRun> const runs =
        robotik::planRuns(experiment, std::nullopt);
    ASSERT_EQ(runs.size(), 5U);
    EXPECT_EQ(runs[0].case_id, "a");
    EXPECT_EQ(runs[0].seed, 7U);
    EXPECT_EQ(runs[1].seed, 1U);
    EXPECT_EQ(runs[4].case_id, "b");
    // A seed given to robotik-run replaces the seeds of the experiment, not
    // those of the regressions.
    std::vector<robotik::ExperimentRun> const seeded =
        robotik::planRuns(experiment, 9U);
    ASSERT_EQ(seeded.size(), 3U);
    EXPECT_EQ(seeded[0].seed, 7U);
    EXPECT_EQ(seeded[2].seed, 9U);
    // The values of the run win over those of the case.
    robotik::ExperimentCase const replay =
        robotik::caseOf(experiment, runs[0]).take();
    EXPECT_EQ(replay.inputs.at("x"), "3");
    EXPECT_EQ(replay.inputs.at("y"), "low");

    std::filesystem::path const unknown =
        write("robotik_unknown.experiment.yaml",
              "experiment:\n  id: runs\n"
              "  regressions: experiments/robotik_runs.regressions.yaml\n"
              "  cases: [ { id: b, scenario: s.scenario.yaml } ]\n");
    robotik::Result<robotik::Experiment> const refused =
        robotik::loadExperiment(unknown);
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.error().find("the experiment has no case 'a'"),
              std::string::npos)
        << refused.error();
    std::filesystem::path const role =
        write("robotik_role.experiment.yaml",
              "experiment:\n  id: runs\n  regressions: experiments/runs.yaml\n"
              "  cases: [ { id: b, scenario: s.scenario.yaml } ]\n");
    EXPECT_FALSE(robotik::loadExperiment(role));
}

// -----------------------------------------------------------------------------
TEST(Experiment, ReadsTheFailedRunsOfItsReport)
{
    robotik::Experiment const experiment =
        regressionExperiment("regressions: []\n");
    robotik::RunReport report;
    report.experiment = "runs";
    robotik::RunRecord passed;
    passed.case_id = "a";
    passed.seed = 1U;
    passed.passed = true;
    robotik::RunRecord failed = passed;
    failed.passed = false;
    failed.seed = 2U;
    failed.inputs = { { "x", "a \"b\"" }, { "y", "low" } };
    report.runs = { passed, failed };
    std::filesystem::path const path =
        std::filesystem::temp_directory_path() / "robotik_runs_report.json";
    {
        std::ofstream file(path);
        robotik::writeJson(report, file);
    }
    std::vector<robotik::ExperimentRun> const runs =
        robotik::readFailedRuns(experiment, path).take();
    ASSERT_EQ(runs.size(), 1U);
    EXPECT_EQ(runs[0].case_id, "a");
    EXPECT_EQ(runs[0].seed, 2U);
    EXPECT_EQ(runs[0].inputs.at("x"), "a \"b\"");

    report.experiment = "other";
    {
        std::ofstream file(path);
        robotik::writeJson(report, file);
    }
    robotik::Result<std::vector<robotik::ExperimentRun>> const other =
        robotik::readFailedRuns(experiment, path);
    ASSERT_FALSE(other);
    EXPECT_NE(other.error().find("the report of 'other'"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Experiment, KeepsEachFailureOnce)
{
    robotik::Experiment experiment = regressionExperiment("regressions: []\n");
    robotik::RunReport report;
    report.experiment = "runs";
    robotik::RunRecord failed;
    failed.case_id = "b";
    failed.seed = 4U;
    failed.inputs = { { "x", "say \"hi\"" } };
    report.runs = { failed, failed };
    EXPECT_EQ(robotik::keepFailures(experiment, report).take(), 1U);
    // Read again: the file holds the run, and keeping it again adds nothing.
    experiment = robotik::loadExperiment(experiment.file).take();
    ASSERT_EQ(experiment.regression_runs.size(), 1U);
    EXPECT_EQ(experiment.regression_runs[0].case_id, "b");
    EXPECT_EQ(experiment.regression_runs[0].seed, 4U);
    EXPECT_EQ(experiment.regression_runs[0].inputs.at("x"), "say \"hi\"");
    EXPECT_EQ(robotik::keepFailures(experiment, report).take(), 0U);

    experiment.regressions.clear();
    EXPECT_FALSE(robotik::keepFailures(experiment, report));
}

// -----------------------------------------------------------------------------
//! An experiment of one case that generates its runs from a scenario with
//! four inputs and a constraint.
static robotik::Result<robotik::Experiment>
generatedExperiment(std::string const& p_case)
{
    std::filesystem::path const package =
        write("robotik_unused.yaml", "").parent_path().parent_path();
    std::filesystem::create_directories(package / "scenarios");
    std::ofstream(package / "scenarios" / "desk.scenario.yaml")
        << "scenario:\n  id: desk\n  world: worlds/w.world.yaml\n"
           "  inputs:\n"
           "    says: { one_of: [nothing, name, all] }\n"
           "    arrival: { range: [0, 1200], step: 600 }\n"
           "    here: { one_of: [true, false] }\n"
           "    speed: { uniform: [0.8, 1.2] }\n"
           "  constraints:\n"
           "    - (implies (input says nothing) (>= (input arrival) 600))\n";
    return robotik::loadExperiment(
        write("robotik_generated.experiment.yaml",
              "experiment:\n  id: generated\n  cases:\n"
              "    - { id: desk, scenario: scenarios/desk.scenario.yaml, " +
                  p_case + " }\n"));
}

// -----------------------------------------------------------------------------
TEST(Experiment, GeneratesEveryCombinationTheConstraintsAllow)
{
    robotik::Experiment const experiment =
        generatedExperiment("inputs: { speed: 1 }, generate: { strategy: all }")
            .take();
    // 3 x 3 x 2 = 18 combinations; says=nothing with arrival=0 is refused.
    ASSERT_EQ(experiment.generations.size(), 1U);
    robotik::Experiment::Generation const& made = experiment.generations[0];
    EXPECT_EQ(made.combinations, 18U);
    EXPECT_EQ(made.refused, 2U);
    EXPECT_EQ(made.cases, 16U);
    ASSERT_EQ(experiment.cases.size(), 16U);
    robotik::ExperimentCase const& first = experiment.cases[0];
    EXPECT_EQ(first.id, "desk[arrival=600,here=true,says=nothing]")
        << "file order, the last input changing first; arrival=0 is refused";
    EXPECT_EQ(first.family, "desk");
    EXPECT_EQ(first.inputs.at("speed"), "1") << "the value of the case stays";
    for (robotik::ExperimentCase const& item : experiment.cases)
    {
        EXPECT_FALSE(item.inputs.at("says") == "nothing" &&
                     item.inputs.at("arrival") == "0")
            << item.id;
    }
}

// -----------------------------------------------------------------------------
TEST(Experiment, PairwiseCoversEveryPairOfValues)
{
    robotik::Experiment const all =
        generatedExperiment("inputs: { speed: 1 }, generate: { strategy: all }")
            .take();
    robotik::Experiment const pairs =
        generatedExperiment(
            "inputs: { speed: 1 }, generate: { strategy: pairwise }")
            .take();
    EXPECT_LT(pairs.cases.size(), all.cases.size());
    // Every pair of values of two inputs that a valid run has is in a
    // chosen run.
    std::vector<std::string> const names = { "says", "arrival", "here" };
    for (robotik::ExperimentCase const& item : all.cases)
    {
        for (std::string const& a : names)
        {
            for (std::string const& b : names)
            {
                bool const found = std::ranges::any_of(
                    pairs.cases,
                    [&](robotik::ExperimentCase const& p_chosen)
                    {
                        return p_chosen.inputs.at(a) == item.inputs.at(a) &&
                               p_chosen.inputs.at(b) == item.inputs.at(b);
                    });
                EXPECT_TRUE(found) << a << "=" << item.inputs.at(a) << ", " << b
                                   << "=" << item.inputs.at(b);
            }
        }
    }
    // The same file gives the same runs.
    robotik::Experiment const again =
        generatedExperiment(
            "inputs: { speed: 1 }, generate: { strategy: pairwise }")
            .take();
    ASSERT_EQ(again.cases.size(), pairs.cases.size());
    for (std::size_t i = 0U; i < pairs.cases.size(); ++i)
    {
        EXPECT_EQ(again.cases[i].id, pairs.cases[i].id);
    }
}

// -----------------------------------------------------------------------------
TEST(Experiment, RandomDrawsItsRunsFromItsSeed)
{
    robotik::Experiment const drawn =
        generatedExperiment("generate: { strategy: random, count: 5, seed: 3 }")
            .take();
    ASSERT_EQ(drawn.cases.size(), 5U);
    for (robotik::ExperimentCase const& item : drawn.cases)
    {
        double const speed = std::stod(item.inputs.at("speed"));
        EXPECT_GE(speed, 0.8);
        EXPECT_LE(speed, 1.2);
    }
    robotik::Experiment const same =
        generatedExperiment("generate: { strategy: random, count: 5, seed: 3 }")
            .take();
    EXPECT_EQ(same.cases[0].id, drawn.cases[0].id);
    robotik::Experiment const other =
        generatedExperiment("generate: { strategy: random, count: 5, seed: 4 }")
            .take();
    EXPECT_NE(other.cases[0].id, drawn.cases[0].id);
}

// -----------------------------------------------------------------------------
TEST(Experiment, AGenerationThatCannotBeMadeIsALoadError)
{
    auto error = [](std::string const& p_case)
    {
        robotik::Result<robotik::Experiment> const loaded =
            generatedExperiment(p_case);
        return loaded ? std::string() : loaded.error();
    };
    EXPECT_NE(
        error("generate: { strategy: all }").find("give generate.samples"),
        std::string::npos)
        << "speed takes any number";
    EXPECT_EQ(error("generate: { strategy: all, samples: 2 }"), "");
    EXPECT_NE(
        error("generate: { strategy: every }").find("all, pairwise or random"),
        std::string::npos);
    EXPECT_NE(error("generate: { strategy: random }").find("needs a count"),
              std::string::npos);
    EXPECT_NE(error("inputs: { says: all, arrival: 0, here: true, speed: 1 }, "
                    "generate: { strategy: all }")
                  .find("no input left to vary"),
              std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Experiment, AGeneratedRunIsKeptByItsFamily)
{
    robotik::Experiment experiment =
        generatedExperiment(
            "inputs: { speed: 1 }, generate: { strategy: pairwise }")
            .take();
    std::filesystem::path const regressions =
        experiment.file.parent_path() / "robotik_generated.regressions.yaml";
    experiment.regressions = regressions;
    std::filesystem::remove(regressions);
    robotik::RunReport report;
    report.experiment = "generated";
    robotik::RunRecord failed;
    failed.case_id = experiment.cases[1].id;
    failed.seed = 3U;
    for (auto const& [name, value] : experiment.cases[1].inputs)
    {
        failed.inputs.emplace_back(name, value);
    }
    report.runs = { failed };
    ASSERT_EQ(robotik::keepFailures(experiment, report).take(), 1U);
    std::ifstream file(regressions);
    std::string const text((std::istreambuf_iterator<char>(file)),
                           std::istreambuf_iterator<char>());
    EXPECT_NE(text.find("case: \"desk\""), std::string::npos) << text;

    // Played again with the values of the run, whatever the generation
    // gives now.
    robotik::ExperimentRun run{ "desk",
                                { { "says", "all" },
                                  { "arrival", "1200" },
                                  { "here", "false" },
                                  { "speed", "0.9" } },
                                3U };
    robotik::ExperimentCase const replay =
        robotik::caseOf(experiment, run).take();
    EXPECT_EQ(replay.id, "desk[arrival=1200,here=false,says=all,speed=0.9]");
    EXPECT_EQ(replay.inputs.at("speed"), "0.9");
}

// -----------------------------------------------------------------------------
TEST(PackagePath, NamesStartAtThePackageRootAndStayInside)
{
    std::filesystem::path const file =
        write("robotik_root.yaml", "experiment: {}\n");
    std::filesystem::path const root =
        std::filesystem::canonical(robotik::packageRoot(file).take());
    EXPECT_EQ(root,
              std::filesystem::canonical(file.parent_path().parent_path()));
    EXPECT_EQ(robotik::packageFile(root, "scenarios/a.yml").take(),
              root / "scenarios" / "a.yml");
    EXPECT_EQ(robotik::packageFile(root, "./worlds/b.yaml").take(),
              root / "worlds" / "b.yaml");
    // ".." is followed: what counts is where the file really is.
    EXPECT_EQ(robotik::packageFile(root, "experiments/../worlds/b.yaml").take(),
              root / "worlds" / "b.yaml");
    EXPECT_TRUE(robotik::packageFile(root, "").take().empty());
    EXPECT_FALSE(robotik::packageFile(root, "../scenarios/a.yml"));
    EXPECT_FALSE(robotik::packageFile(root, "scenarios/../../a.yml"));
    EXPECT_FALSE(robotik::packageFile(root, ".."));
    EXPECT_FALSE(robotik::packageFile(root, "/etc/passwd"));
    EXPECT_FALSE(robotik::packageRoot("/robotik_no_package/a.yml"));

    // A symbolic link is followed too: inside the package it is accepted,
    // pointing out of it, refused.
    std::error_code error;
    std::filesystem::remove(root / "inside", error);
    std::filesystem::remove(root / "outside", error);
    std::filesystem::create_directory_symlink(root / "experiments",
                                              root / "inside");
    std::filesystem::create_directory_symlink(root.parent_path(),
                                              root / "outside");
    EXPECT_EQ(robotik::packageFile(root, "inside/robotik_root.yaml").take(), file);
    EXPECT_FALSE(robotik::packageFile(root, "outside/x.yml"));

    std::filesystem::path const escape =
        write("robotik_escape.yaml",
              "experiment:\n  id: x\n  cases:\n    - { id: a, scenario: "
              "../scenarios/s.yml }\n");
    EXPECT_FALSE(robotik::loadExperiment(escape));
}

// -----------------------------------------------------------------------------
TEST(RunReport, JsonEscapesAndCountsRuns)
{
    robotik::RunReport report;
    report.experiment = "say \"hi\"";
    robotik::RunRecord run;
    run.case_id = "a\\b";
    run.passed = true;
    run.metrics.emplace_back("x", std::nullopt);
    report.runs.push_back(run);
    EXPECT_TRUE(robotik::passed(report));
    std::ostringstream json;
    robotik::writeJson(report, json);
    EXPECT_NE(json.str().find("\"say \\\"hi\\\"\""), std::string::npos)
        << json.str();
    EXPECT_NE(json.str().find("\"a\\\\b\""), std::string::npos);
    EXPECT_NE(json.str().find("\"x\": null"), std::string::npos);
    report.runs.back().passed = false;
    EXPECT_FALSE(robotik::passed(report));
}

// -----------------------------------------------------------------------------
TEST(RunReport, CoverageCountsEachAssertionInTheRunsThatHaveIt)
{
    using Verdict = robotik::Check::Verdict;
    auto check = [](std::string p_text, Verdict p_verdict)
    {
        robotik::Check made;
        made.text = std::move(p_text);
        made.verdict = p_verdict;
        return made;
    };
    robotik::RunReport report;
    for (char const* const here : { "true", "false" })
    {
        robotik::RunRecord run;
        run.scenario = "desk";
        run.passed = true;
        run.inputs = { { "here", here } };
        bool const is_here = std::string(here) == "true";
        // Two assertions with the same text, apart.
        run.checks = { check("(said robot hello)",
                             is_here ? Verdict::Passed
                                     : Verdict::NotApplicable),
                       check("(said robot hello)", Verdict::NotApplicable) };
        report.runs.push_back(run);
    }
    robotik::RunRecord other;
    other.scenario = "hall";
    other.passed = true;
    other.checks = { check("(event_done a)", Verdict::Passed) };
    report.runs.push_back(other);
    std::ostringstream text;
    robotik::writeText(report, text);
    EXPECT_NE(text.str().find("here:  true (1, 0)  false (1, 0)"),
              std::string::npos)
        << text.str();
    EXPECT_NE(text.str().find(
                  "not applicable in 1/2 runs of desk: (said robot hello)\n"
                  "not applicable in 2/2 runs of desk: (said robot hello)\n"),
              std::string::npos)
        << text.str();
    EXPECT_EQ(text.str().find("(event_done a)"), std::string::npos)
        << "an assertion judged in every run is not listed";
}

// -----------------------------------------------------------------------------
//! The world uses the six-axis arm. Its model file identifies the unit of each
//! joint.
static robotik::CellDesc armWorld()
{
    robotik::CellDesc world;
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = assetFile("robotik.robots.generic.arm6.robot_6axis");
    world.entities.push_back(arm);
    return world;
}

// -----------------------------------------------------------------------------
TEST(Trajectory, ReadsCartesianAndJointPaths)
{
    robotik::CellDesc const world = armWorld();
    robotik::Trajectory const read = robotik::loadTrajectory(repoFile(
        "demos/Painter/scenarios/trajectories/red_stroke.trajectory.yaml"), world).take();
    auto const* stroke = std::get_if<robotik::CartesianTrajectory>(&read);
    ASSERT_NE(stroke, nullptr);
    EXPECT_EQ(stroke->frame, "easel.canvas_mount");
    ASSERT_EQ(stroke->waypoints.size(), 5U);
    EXPECT_DOUBLE_EQ(stroke->waypoints[1].pose.position.x, 0.08);
    EXPECT_EQ(stroke->path, robotik::CartesianTrajectory::Path::Joint);

    robotik::Trajectory const values = robotik::loadTrajectory(
        repoFile("tests/Scenario/fixtures/joint_path.trajectory.yaml"), world).take();
    auto const* joints = std::get_if<robotik::JointTrajectory>(&values);
    ASSERT_NE(joints, nullptr);
    ASSERT_EQ(joints->waypoints.size(), 2U);
    EXPECT_DOUBLE_EQ(joints->waypoints[1].posture.angles.at("joint1").value(), 0.5);
    EXPECT_FALSE(joints->waypoints[1].duration.has_value());

    EXPECT_FALSE(robotik::loadTrajectory(repoFile(
                     "tests/Scenario/fixtures/bad_path.trajectory.yaml"), world));
    // The joints of a joint trajectory are joints of the world.
    EXPECT_FALSE(robotik::loadTrajectory(
        repoFile("tests/Scenario/fixtures/joint_path.trajectory.yaml"),
        robotik::CellDesc{}));
}

// -----------------------------------------------------------------------------
TEST(Trajectory, ASavedTrajectoryReadsBackTheSame)
{
    using namespace robotik::literals;
    robotik::CellDesc const world = armWorld();
    std::filesystem::path const file =
        std::filesystem::temp_directory_path() / "robotik_saved.trajectory.yaml";

    robotik::JointTrajectory taught;
    taught.waypoints.push_back(
        { "home \"A\"", { .angles = { { "joint1", 0.1_rad }, { "joint2", 0.3_rad } } }, 2.0_s });
    taught.waypoints.push_back(
        { "", { .angles = { { "joint1", -0.25_rad } } }, std::nullopt });
    ASSERT_TRUE(robotik::saveTrajectory(file, taught));
    robotik::Trajectory const read = robotik::loadTrajectory(file, world).take();
    auto const& joints = std::get<robotik::JointTrajectory>(read);
    ASSERT_EQ(joints.waypoints.size(), 2U);
    EXPECT_EQ(joints.waypoints[0].label, "home \"A\"");
    EXPECT_DOUBLE_EQ(joints.waypoints[0].duration->value(), 2.0);
    EXPECT_DOUBLE_EQ(joints.waypoints[0].posture.angles.at("joint2").value(), 0.3);
    EXPECT_FALSE(joints.waypoints[1].duration.has_value());
    EXPECT_EQ(joints.waypoints[1].posture.angles.size(), 1U);

    robotik::CartesianTrajectory line;
    line.frame = "arm";
    line.tool_frame = "tool0";
    line.path = robotik::CartesianTrajectory::Path::Linear;
    robotik::Pose const pose{ { 0.4, -0.1, 0.3 },
                              robotik::Quaternion(0.5, 0.5, 0.5, 0.5) };
    line.waypoints.push_back(
        { "dot", pose, robotik::JointPosture{ .angles = { { "joint3", 1.2_rad } } }, 1.5_s });
    ASSERT_TRUE(robotik::saveTrajectory(file, line));
    robotik::Trajectory const again = robotik::loadTrajectory(file, world).take();
    auto const& cartesian = std::get<robotik::CartesianTrajectory>(again);
    EXPECT_EQ(cartesian.frame, "arm");
    EXPECT_EQ(cartesian.tool_frame, "tool0");
    EXPECT_EQ(cartesian.path, robotik::CartesianTrajectory::Path::Linear);
    ASSERT_EQ(cartesian.waypoints.size(), 1U);
    EXPECT_DOUBLE_EQ(cartesian.waypoints[0].pose.position.y, -0.1);
    EXPECT_NEAR(cartesian.waypoints[0].pose.rotation.x, 0.5, 1e-12);
    ASSERT_TRUE(cartesian.waypoints[0].seed.has_value());
    EXPECT_DOUBLE_EQ(cartesian.waypoints[0].seed->angles.at("joint3").value(), 1.2);
    std::filesystem::remove(file);
}
