// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Play.hpp
//! Plays a scenario from its start to its end, every run of an experiment,
//! or a factory, and gives what came out: the loops of robotik-run, for any
//! program.
//!
//! Why: robotik-run, robotik-sim --headless and the C interface of Python
//! (@c rk_run) must play a run the same way: the same step, the same safety
//! net for a scenario without a timeout, the same wait for a language model.
//! These functions are that loop; the hosts only read their command line
//! and print. The output is a @ref robotik::RunRecord, the line of the
//! report (RunReport.hpp).
//!
//! @code
//! // robotik-run reach.scenario.yaml --seed 3 --input speed=2
//! robotik::Result<robotik::StandaloneSimulation> opened = robotik::openScenario(
//!     "lib/robotik/plugins/HelloWorld/scenarios/reach.scenario.yaml",
//!     { .inputs = { { "speed", "2" } } });
//! if (!opened)
//!     return fail(opened.error());
//! robotik::RunRecord const record = robotik::playRun(
//!     opened.value(), { .seed = 3U });
//! std::cout << (record.passed ? "pass" : "fail") << '\n';
//! @endcode
//!
//! @par Contract
//! - Promises: a run ends when its scenario ends, at its timeout, or after
//!   @ref robotik::HEADLESS_TIMEOUT of host time; then the final assertions
//!   are evaluated (@c Simulation::conclude). A file that does not load is
//!   a message (a @c Result, or the @c error of the record), not an
//!   exception.
//! - When: outside the control cycle. These are the loops of a host: they
//!   allocate, sleep to keep the pace (@ref robotik::Pacer) and read the
//!   wall clock; the steps they call follow the rules of the cycle.
//! - Limits: one thread; with a view, the thread of its OpenGL context.
//!   Each run of an experiment loads its plugin and reads its files again,
//!   so a run never sees the state of the previous one.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/Pacer.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/Experiment.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <iosfwd>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

class Factory;

//! The step of the host loop: the period of the scenario logic and of the
//! plugin.
inline constexpr Seconds HEADLESS_STEP{ 0.01 };
//! The safety net: host time after which a run stops, for a scenario
//! without a timeout or a plugin that never advances the clock.
inline constexpr Seconds HEADLESS_TIMEOUT{ 600.0 };

// ----------------------------------------------------------------------------
//! Attaches a 3D view to a simulation just opened and returns it: the run
//! keeps it alive until it ends, then lets it go before the simulation.
//! robotik-sim --headless gives one that draws the camera pictures of a
//! sensed scenario offscreen. Empty: headless.
// ----------------------------------------------------------------------------
using Watcher = std::function<std::shared_ptr<void>(StandaloneSimulation&)>;

// ****************************************************************************
//! What the user chose for a scenario before it opens (@ref openScenario).
// ****************************************************************************
struct ScenarioChoices
{
    //! Values of inputs of the scenario, by name, as text (@c --input);
    //! the others take their default.
    std::map<std::string, std::string, std::less<>> inputs{};
    //! Name of the language model of every dialog (@c --llm), instead of
    //! the one of the scenario; empty keeps it.
    std::string llm{};
    //! One more folder of plugin packages, searched first; empty for none.
    std::filesystem::path plugins{};
};

// ****************************************************************************
//! How one run goes (@ref playRun).
// ****************************************************************************
struct RunOptions
{
    //! Case of the experiment, or @c "default" for a scenario alone.
    std::string case_id{ "default" };
    //! Seed of the run; none keeps the seed of the scenario file.
    std::optional<std::uint64_t> seed{};
    //! Metrics copied into the record (@c "time", @c "laps").
    std::vector<std::string> metrics{ "time" };
    //! As fast as possible, or real time times a factor (@c --real-time).
    Pacer pace{};
    //! Where to say that the run waits for its language model; null says
    //! nothing.
    std::ostream* log = nullptr;
    //! Called after each step with the simulation, to draw a view or show
    //! a progress; empty for none. It runs in the thread of the run. It
    //! returns false to stop the run there (the user closed the window):
    //! the record then gives the verdicts at that time.
    std::function<bool(Simulation const&)> stepped{};
};

// ****************************************************************************
//! How the runs of an experiment go (@ref playExperiment).
// ****************************************************************************
struct ExperimentOptions
{
    //! The runs to play, in order (@ref planRuns, or @ref readFailedRuns).
    std::vector<ExperimentRun> runs{};
    //! Name of the language model of every dialog; empty keeps the one of
    //! each case.
    std::string llm{};
    //! As fast as possible, or real time times a factor.
    Pacer pace{};
    //! Where to say that a run waits for its language model; null says
    //! nothing.
    std::ostream* log = nullptr;
    //! Called after each run, before its simulation closes (to print its
    //! trace); empty for none. Not called for a run that did not open.
    std::function<void(Simulation const&)> finished{};
    //! Called with the record of each run, in the order of @ref runs, as
    //! soon as it and the runs before it are made; empty for none.
    std::function<void(RunRecord const&)> recorded{};
    //! The runs played at the same time, each on a thread of its own: 1 one
    //! after the other, 0 one per core. The report is the same, in the same
    //! order; @ref finished is then called by one run at a time, in the
    //! order the runs end.
    std::size_t jobs = 1;
    //! Attaches a 3D view to each run (@ref Watcher): the pictures of the
    //! cameras of a sensed scenario (robotik-sim --headless draws them
    //! offscreen). Empty: headless. With a view, the runs are played one
    //! after the other on the calling thread, where its OpenGL context is
    //! current, whatever @ref jobs.
    Watcher watch{};
};

// ----------------------------------------------------------------------------
//! Opens a scenario file of a plugin package with the inputs, the language
//! model chosen by the user.
//! @return The simulation, reset with the seed of the file, or why it does
//!   not load (a file, an input value, a plugin).
// ----------------------------------------------------------------------------
[[nodiscard]] Result<StandaloneSimulation>
openScenario(std::filesystem::path const& p_file,
             ScenarioChoices const& p_choices = {});

// ----------------------------------------------------------------------------
//! Opens one case of an experiment: its scenario with the overrides and the
//! inputs of the case.
//! @param p_llm Name of the language model of every dialog; empty keeps the
//!   one of the case.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<StandaloneSimulation>
openCase(Experiment const& p_experiment,
         ExperimentCase const& p_case,
         std::string const& p_llm = {});

// ----------------------------------------------------------------------------
//! Plays an opened scenario until it ends (see the file), then evaluates
//! its final assertions.
//!
//! A run whose language model answers in wall time (a real model) follows
//! the wall clock while the model thinks, whatever the pace; that time is
//! left out of the pace of the rest of the run. The clock starts when the
//! model is loaded.
//! @param p_opened The simulation, as @ref openScenario or @ref openCase
//!   gave it; it stays open after the run, to read its trace.
//! @return Its record: verdicts, checks, metrics, how to play it again.
// ----------------------------------------------------------------------------
[[nodiscard]] RunRecord playRun(StandaloneSimulation& p_opened,
                                RunOptions const& p_options);

// ----------------------------------------------------------------------------
//! Plays the runs of an experiment, @ref ExperimentOptions::jobs at a time.
//! A run that does not open, or that throws, is a record with its
//! @c error, and the next one is played. Each run opens its own simulation:
//! the runs share nothing, so the report does not depend on the threads.
//! @return The report: the id of the experiment and the record of each run.
// ----------------------------------------------------------------------------
[[nodiscard]] RunReport playExperiment(Experiment const& p_experiment,
                                       ExperimentOptions const& p_options);

// ----------------------------------------------------------------------------
//! Plays a factory until its job is done, its timeout or the safety net,
//! then evaluates its final assertions.
// ----------------------------------------------------------------------------
void playFactory(Factory& p_factory, Pacer const& p_pace);

// ----------------------------------------------------------------------------
//! Writes what a finished run did, one line each: the story, each skill run
//! (start, state, why it failed, duration), each plan of the planner.
//! robotik-run prints it after a scenario, and after each run with
//! @c --trace.
// ----------------------------------------------------------------------------
void writeTrace(Simulation const& p_simulation, std::ostream& p_out);

} // namespace robotik
