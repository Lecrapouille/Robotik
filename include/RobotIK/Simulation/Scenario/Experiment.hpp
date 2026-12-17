// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Experiment.hpp
//! Runs several versions of a scenario and compares their results.
//!
//! @code
//! experiment:
//!   id: painter_experiment
//!   seeds: [7, 8]                      # every case, every seed
//!   cases:
//!     - id: nominal
//!       scenario: scenarios/painter.scenario.yaml
//!     - id: slippery_easel
//!       scenario: scenarios/painter.scenario.yaml
//!       overrides:                     # applied before the files are read
//!         world.entities.easel.friction: 0.05
//!     - id: camera_failure
//!       scenario: scenarios/pick_and_place.scenario.yaml
//!       controller: { behavior_tree: scenarios/other.bt.yaml }
//!       setup:
//!         - inject_fault: { resource: wrist_camera, at: 2.0, action: disable }
//!     - id: late_visitor
//!       scenario: scenarios/check_in.scenario.yaml
//!       inputs: { arrival: 1200 }      # values of the scenario inputs
//!     - id: check_in                 # one case per combination of inputs
//!       scenario: scenarios/check_in.scenario.yaml
//!       generate: { strategy: pairwise, samples: 3 }
//!   regressions: experiments/painter.regressions.yaml   # played first
//!   evaluation:
//!     assertions:                      # added to the scenario's own
//!       - { condition: (< (pose_error easel) 0.002), phase: always }
//!     metrics: [ time, (pose_error easel), (collision_count robot) ]
//! @endcode
//!
//! A case is a variant of the experiment, not a mutation of the previous
//! one: each run rebuilds its world from the files, then resets it with its
//! seed. An optional @c world: replaces the world of every scenario.
//!
//! @par Contract
//! - Promises: @c loadExperiment returns a @c Result; each case rebuilds its
//!   world from the files.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! One variant of an experiment.
//!
//! @code
//! for (robotik::ExperimentCase const& c : experiment.cases)
//!     std::cout << c.id << ": " << c.scenario << ", "
//!               << c.overrides.size() << " overrides\n";
//! @endcode
// ****************************************************************************
struct ExperimentCase
{
    //! Case id, unique in the experiment.
    std::string id;
    //! Scenario file of the case.
    std::filesystem::path scenario;
    //! Replaces the scenario controller when set.
    std::filesystem::path behavior_tree;
    //! Dotted path (scenario.* or world.*) and the value to put there.
    std::vector<std::pair<std::string, ConfigNode>> overrides;
    //! Faults added to those of the scenario.
    std::vector<Fault> faults;
    //! Random faults added to those of the scenario.
    std::vector<RandomFault> random_faults;
    //! Values of inputs of the scenario, by name, as text; the others keep
    //! their default.
    std::map<std::string, std::string, std::less<>> inputs;
    //! The id of the case that generated this one (@c generate:), e.g.
    //! @c check_in for @c check_in[arrival=600]; empty for a case written
    //! in the file.
    std::string family;
};

// ****************************************************************************
//! One run an experiment plays: a case, values of its inputs, a seed.
//!
//! A failed run is written as one (the run report, a regressions file), so
//! that it can be played again alone, with the same values and the same
//! seed (@ref readFailedRuns, @ref keepFailures).
//!
//! @code{.yaml}
//! # experiments/reception.regressions.yaml
//! regressions:
//!   - { case: check_in, seed: 2, inputs: { arrival: "600", host_here: "false" } }
//! @endcode
// ****************************************************************************
struct ExperimentRun
{
    //! Id of a case of the experiment.
    std::string case_id;
    //! Values of inputs, added to those of the case (they win).
    std::map<std::string, std::string, std::less<>> inputs;
    //! Seed of the run; none: the seed of the scenario.
    std::optional<std::uint64_t> seed;
};

// ****************************************************************************
//! Parsed experiment file.
//!
//! One scenario run once tells little: it may pass by luck. An experiment
//! runs several cases (a controller, an override of the world, a fault
//! injected) with several seeds, and the report compares them. Each case is
//! run once per seed; @ref scenarioOf builds what one run needs. The cases
//! change the files before they are read (overrides), so a case is a
//! scenario like any other and is judged by the same assertions.
//!
//! @code
//! auto const experiment = robotik::loadExperiment(file).take();
//! for (auto const& c : experiment.cases)
//!     for (std::uint64_t seed : experiment.seeds)
//!         run(robotik::scenarioOf(experiment, c, assets).take(), robotik::Seed(seed));
//! @endcode
// ****************************************************************************
struct Experiment
{
    //! What @c generate: made of one case, for the report.
    struct Generation
    {
        //! Id of the case written in the file.
        std::string case_id;
        //! @c all, @c pairwise or @c random.
        std::string strategy;
        //! Combinations of the values (or draws, for @c random).
        std::size_t combinations = 0U;
        //! Of them, how many the constraints of the scenario refused.
        std::size_t refused = 0U;
        //! Cases made.
        std::size_t cases = 0U;
    };

    //! Experiment id.
    std::string id;
    //! Free text for the user.
    std::string description;
    //! File the experiment was read from.
    std::filesystem::path file;
    //! Replaces the world of every scenario when set.
    std::filesystem::path world;
    //! Empty: each scenario runs with its own seed.
    std::vector<std::uint64_t> seeds;
    //! Variants to run.
    std::vector<ExperimentCase> cases;
    //! Assertions added to those of every scenario.
    std::vector<AssertionSpec> assertions;
    //! Values recorded at the end of every run (metric names or queries).
    std::vector<std::string> metrics;
    //! The @c x.regressions.yaml file (@c regressions:); empty for none.
    std::filesystem::path regressions;
    //! The runs of this file, played before the others.
    std::vector<ExperimentRun> regression_runs;
    //! One per case with @c generate:, in file order.
    std::vector<Generation> generations;
};

// ----------------------------------------------------------------------------
//! Reads an experiment file.
//! @param p_path A @c x.experiment.yaml file.
//! @return The experiment; the error names the file and the field at fault.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Experiment> loadExperiment(std::filesystem::path const& p_path);

// ----------------------------------------------------------------------------
//! Tells whether a YAML file is an experiment, whatever its name.
//! @param p_path YAML file to look at.
//! @return True when its root holds @c experiment:.
// ----------------------------------------------------------------------------
[[nodiscard]] bool isExperiment(std::filesystem::path const& p_path);

// ----------------------------------------------------------------------------
//! Builds the scenario of one case: world, overrides, controller, extra
//! faults and extra assertions are applied.
//! @param p_experiment Experiment the case belongs to.
//! @param p_case Case of this experiment.
//! @param p_assets Resolves the models named by the files.
//! @param p_llm The language model of every dialog (@c ScenarioSource::llm);
//!   empty: the model of each scenario.
//! @return The scenario ready to run, or why it cannot be built.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Scenario> scenarioOf(Experiment const& p_experiment,
                                          ExperimentCase const& p_case,
                                          AssetResolver const& p_assets,
                                          std::string_view p_llm = {});

// ----------------------------------------------------------------------------
//! The runs of an experiment, in the order to play them: the regressions
//! first, then each case with each seed.
//! @param p_experiment The experiment.
//! @param p_seed A seed that replaces the seeds of the experiment (not
//!   those of the regressions); none: the seeds of the experiment, or the
//!   seed of each scenario when it gives none.
//! @return The runs.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<ExperimentRun>
planRuns(Experiment const& p_experiment, std::optional<std::uint64_t> p_seed);

// ----------------------------------------------------------------------------
//! The case of a run, with the inputs of the run added.
//! @param p_experiment The experiment.
//! @param p_run A run of this experiment.
//! @return The case; fails when the experiment has no such case.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<ExperimentCase> caseOf(Experiment const& p_experiment,
                                            ExperimentRun const& p_run);

// ----------------------------------------------------------------------------
//! The runs that failed in a JSON run report of this experiment, to play
//! them again (@c robotik-run @c --only-failed).
//! @param p_experiment The experiment.
//! @param p_report A file written by @c robotik-run @c --report.
//! @return The failed runs, with their values and seeds; fails when the
//!   file cannot be read, is the report of another experiment, or names a
//!   case the experiment no longer has.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::vector<ExperimentRun>>
readFailedRuns(Experiment const& p_experiment,
               std::filesystem::path const& p_report);

// ----------------------------------------------------------------------------
//! Adds the failed runs of a report to the regressions file of the
//! experiment, without the runs it already has (@c robotik-run
//! @c --keep-failures). It writes the file again, with every run.
//! @param p_experiment The experiment, with its @c regressions:.
//! @param p_report The runs just played.
//! @return How many runs were added; fails when the experiment has no
//!   regressions file or the file cannot be written.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::size_t> keepFailures(Experiment const& p_experiment,
                                               RunReport const& p_report);

} // namespace robotik
