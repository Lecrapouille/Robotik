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
    options.stepped = [&steps](robotik::Simulation const&) noexcept { ++steps; };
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
