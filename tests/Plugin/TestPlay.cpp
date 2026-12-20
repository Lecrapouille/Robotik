// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/Play.hpp"

#include <filesystem>
#include <sstream>
#include <string>
#include <vector>

// -----------------------------------------------------------------------------
//! A scenario of a package without a library: a person walks to a desk.
static std::filesystem::path deskWalk()
{
    return repoFile(
        "tests/Plugin/fixtures/scenarios_only/scenarios/desk_walk.scenario.yaml");
}

// -----------------------------------------------------------------------------
//! The plugin packages of the build, next to the test program.
static std::filesystem::path builtPlugins()
{
    std::error_code error;
    std::filesystem::path const program =
        std::filesystem::read_symlink("/proc/self/exe", error);
    return program.parent_path().parent_path() / "lib" / "robotik" / "plugins";
}

// -----------------------------------------------------------------------------
TEST(Play, PlaysAScenarioToItsEndWithTheSeedAsked)
{
    robotik::Result<robotik::StandaloneSimulation> opened =
        robotik::openScenario(deskWalk());
    ASSERT_TRUE(opened) << opened.error();
    std::size_t steps = 0U;
    robotik::RunOptions options{ .seed = 7U };
    options.stepped = [&steps](robotik::Simulation const&) noexcept
    {
        ++steps;
        return true;
    };
    robotik::RunRecord const record = robotik::playRun(opened.value(), options);

    EXPECT_TRUE(record.error.empty()) << record.error;
    EXPECT_TRUE(record.passed);
    EXPECT_EQ(record.seed, 7U);
    EXPECT_EQ(record.case_id, "default");
    EXPECT_EQ(record.scenario, "desk_walk");
    EXPECT_GT(steps, 0U);
    EXPECT_TRUE(opened.value().simulation().finished());

    // The trace tells the story of the run that is still open.
    std::ostringstream trace;
    robotik::writeTrace(opened.value().simulation(), trace);
    EXPECT_NE(trace.str().find("story"), std::string::npos) << trace.str();
}

// -----------------------------------------------------------------------------
TEST(Play, AnInputTheScenarioDoesNotHaveIsAMessage)
{
    robotik::Result<robotik::StandaloneSimulation> const opened =
        robotik::openScenario(deskWalk(), { .inputs = { { "nope", "1" } } });
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("nope"), std::string::npos) << opened.error();
}

// -----------------------------------------------------------------------------
TEST(Play, PlaysEveryRunOfAnExperiment)
{
    std::filesystem::path const package = builtPlugins() / "HelloWorld";
    if (!std::filesystem::is_regular_file(package / "librobotik_hello_world.so"))
    {
        GTEST_SKIP() << "hello world plugin is not built";
    }
    robotik::Result<robotik::Experiment> loaded =
        robotik::loadExperiment(package / "experiments/hello.experiment.yaml");
    ASSERT_TRUE(loaded) << loaded.error();
    robotik::Experiment const experiment = loaded.take();
    std::size_t finished = 0U;
    std::size_t recorded = 0U;
    robotik::ExperimentOptions options{ .runs = robotik::planRuns(experiment, std::nullopt) };
    options.finished = [&finished](robotik::Simulation const&) noexcept { ++finished; };
    options.recorded = [&recorded](robotik::RunRecord const&) noexcept { ++recorded; };
    robotik::RunReport const report = robotik::playExperiment(experiment, options);

    EXPECT_EQ(report.experiment, "hello_experiment");
    ASSERT_EQ(report.runs.size(), 6U);
    EXPECT_EQ(finished, 6U);
    EXPECT_EQ(recorded, 6U);
    EXPECT_TRUE(robotik::passed(report));
    EXPECT_EQ(report.runs.front().seed, 1U);
    EXPECT_EQ(report.runs[1].seed, 2U);
}

// -----------------------------------------------------------------------------
TEST(Play, RunsPlayedAtTheSameTimeGiveTheSameReportInTheSameOrder)
{
    std::filesystem::path const package = builtPlugins() / "HelloWorld";
    if (!std::filesystem::is_regular_file(package / "librobotik_hello_world.so"))
    {
        GTEST_SKIP() << "hello world plugin is not built";
    }
    robotik::Result<robotik::Experiment> loaded =
        robotik::loadExperiment(package / "experiments/hello.experiment.yaml");
    ASSERT_TRUE(loaded) << loaded.error();
    robotik::Experiment const experiment = loaded.take();
    auto play = [&experiment](std::size_t p_jobs, std::vector<std::string>& p_order)
    {
        robotik::ExperimentOptions options{ .runs = robotik::planRuns(experiment, std::nullopt),
                                            .jobs = p_jobs };
        options.recorded = [&p_order](robotik::RunRecord const& p_record)
        { p_order.push_back(p_record.case_id + "/" + std::to_string(p_record.seed)); };
        return robotik::playExperiment(experiment, options);
    };
    std::vector<std::string> alone;
    std::vector<std::string> together;
    robotik::RunReport const one = play(1U, alone);
    robotik::RunReport const four = play(4U, together);

    ASSERT_EQ(four.runs.size(), one.runs.size());
    EXPECT_EQ(together, alone) << "recorded is called in the order of the runs";
    for (std::size_t k = 0; k < one.runs.size(); ++k)
    {
        EXPECT_EQ(four.runs[k].case_id, one.runs[k].case_id);
        EXPECT_EQ(four.runs[k].seed, one.runs[k].seed);
        EXPECT_EQ(four.runs[k].passed, one.runs[k].passed);
        EXPECT_EQ(four.runs[k].outcome, one.runs[k].outcome);
        EXPECT_EQ(four.runs[k].time, one.runs[k].time);
    }
}
