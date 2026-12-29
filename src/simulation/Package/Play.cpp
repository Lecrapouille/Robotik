// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Play.hpp"

#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Package/Factory.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <mutex>
#include <ostream>
#include <thread>
#include <utility>
#include <vector>

namespace robotik
{

//! The clock of the pace, never read by a decision of the mission.
using WallClock = std::chrono::steady_clock;

// ----------------------------------------------------------------------------
//! Wall time since @p p_from, in seconds.
static double wallSince(WallClock::time_point p_from)
{
    return std::chrono::duration<double>(WallClock::now() - p_from).count();
}

// ----------------------------------------------------------------------------
//! Sleeps until the pace allows @p p_host seconds of host time since
//! @p p_start, the wall time @p p_left_out (a model thinking) left out.
static void waitForPace(Pacer const& p_pace,
                        double p_left_out,
                        double p_host,
                        WallClock::time_point p_start)
{
    while (
        allowedTime(p_pace, Seconds(wallSince(p_start) - p_left_out)).value() <
        p_host)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

// ----------------------------------------------------------------------------
//! The record of a run that did not open.
static RunRecord failedRun(std::string p_error,
                           std::string p_scenario,
                           std::string p_case,
                           std::optional<std::uint64_t> p_seed)
{
    RunRecord failed;
    failed.case_id = std::move(p_case);
    failed.scenario = std::move(p_scenario);
    failed.seed = p_seed.value_or(0U);
    failed.error = std::move(p_error);
    return failed;
}

// ----------------------------------------------------------------------------
Result<StandaloneSimulation> openScenario(std::filesystem::path const& p_file,
                                          ScenarioChoices const& p_choices)
{
    StandaloneSimulation::PluginSetup setup;
    setup.plugins = p_choices.plugins;
    // Neither inputs nor a model: the plugin reads the file as it is.
    if (!p_choices.inputs.empty() || !p_choices.llm.empty())
    {
        setup.scenario =
            [file = p_file, inputs = p_choices.inputs, llm = p_choices.llm](
                AssetResolver const& p_assets) -> Result<Scenario>
        {
            ROBOTIK_TRY_LET(source, loadScenarioSource(file));
            source.inputs = inputs;
            source.llm = llm;
            return readScenario(source, p_assets);
        };
    }
    return StandaloneSimulation::openPlugin(p_file, std::move(setup));
}

// ----------------------------------------------------------------------------
Result<StandaloneSimulation> openCase(Experiment const& p_experiment,
                                      ExperimentCase const& p_case,
                                      std::string const& p_llm)
{
    StandaloneSimulation::PluginSetup setup;
    setup.scenario = [&p_experiment, llm = p_llm, item = p_case](
                         AssetResolver const& p_assets)
    { return scenarioOf(p_experiment, item, p_assets, llm); };
    return StandaloneSimulation::openPlugin(p_case.scenario, std::move(setup));
}

// ----------------------------------------------------------------------------
RunRecord playRun(StandaloneSimulation& p_opened, RunOptions const& p_options)
{
    Simulation& simulation = p_opened.simulation();
    if (p_options.seed)
    {
        simulation.reset(Seed{ *p_options.seed });
    }
    // Simulated time is summed across resets: a plugin that owns the clock
    // may restart episodes and rewind it. The scenario timeout bounds the
    // whole run; the host time bounds a plugin that never advances it.
    double const dt = HEADLESS_STEP.value();
    double const timeout = simulation.scenario().timeout.value();
    double const limit = timeout > 0.0 ? timeout : HEADLESS_TIMEOUT.value();
    double simulated = 0.0;
    double host = 0.0;
    Seconds last = simulation.time();
    // While a real language model thinks, its delay is wall time: the run
    // follows the wall clock at x1 (neither faster nor slower), and that
    // time is left out of the pace of the rest of the run.
    MissionDialog const* const dialog = simulation.mission().findDialog();
    // A robot loads its language model when it boots, before its job: the
    // clock starts when the model is ready (LlmSpec::warm_up).
    if (dialog != nullptr && !dialog->isReady())
    {
        if (p_options.log != nullptr)
        {
            *p_options.log << "Loading the language model "
                           << dialog->getModel()->getName() << "..."
                           << std::endl;
        }
        while (!dialog->isReady())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    WallClock::time_point const start = WallClock::now();
    std::optional<WallClock::time_point> thinking;
    double thinking_host = 0.0;
    double thought_wall = 0.0;
    double thought_host = 0.0;
    while (!simulation.finished() && simulated < limit &&
           host < HEADLESS_TIMEOUT.value())
    {
        if (dialog != nullptr && dialog->isThinkingInWallTime())
        {
            if (!thinking)
            {
                thinking = WallClock::now();
                thinking_host = host;
            }
            while (wallSince(*thinking) < host - thinking_host + dt)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        else
        {
            if (thinking)
            {
                thought_wall += wallSince(*thinking);
                thought_host += host - thinking_host;
                thinking.reset();
            }
            waitForPace(
                p_options.pace, thought_wall, host - thought_host + dt, start);
        }
        p_opened.step(HEADLESS_STEP);
        Seconds const now = simulation.time();
        simulated += now >= last ? (now - last).value() : now.value();
        last = now;
        host += dt;
        if (p_options.stepped && !p_options.stepped(simulation))
        {
            break;
        }
    }
    simulation.conclude();
    return captureRun(simulation, p_options.case_id, p_options.metrics);
}

// ----------------------------------------------------------------------------
//! Plays run @p p_planned of an experiment. @p p_finished is called with the
//! simulation of the run before it closes, under @p p_lock.
// ----------------------------------------------------------------------------
static RunRecord playPlanned(Experiment const& p_experiment,
                             ExperimentOptions const& p_options,
                             ExperimentRun const& p_planned,
                             std::mutex& p_lock)
{
    Result<ExperimentCase> found = caseOf(p_experiment, p_planned);
    if (!found)
    {
        return failedRun(found.error(), {}, p_planned.case_id, p_planned.seed);
    }
    ExperimentCase const item = found.take();
    std::string const scenario = item.scenario.stem().string();
    try
    {
        Result<StandaloneSimulation> opened =
            openCase(p_experiment, item, p_options.llm);
        if (!opened)
        {
            return failedRun(opened.error(), scenario, item.id, p_planned.seed);
        }
        // Let go before the simulation (declared after it).
        std::shared_ptr<void> const watching =
            p_options.watch ? p_options.watch(opened.value()) : nullptr;
        if (Result<void> seen =
                opened.value().simulation().mission().checkPictures();
            !seen)
        {
            return failedRun(seen.error(), scenario, item.id, p_planned.seed);
        }
        RunOptions const options{ .case_id = item.id,
                                  .seed = p_planned.seed,
                                  .metrics = p_experiment.metrics,
                                  .pace = p_options.pace,
                                  .log = p_options.log };
        RunRecord record = playRun(opened.value(), options);
        if (p_options.finished)
        {
            std::lock_guard const lock(p_lock);
            p_options.finished(opened.value().simulation());
        }
        return record;
    }
    catch (std::exception const& e)
    {
        // On a worker thread an exception would end the program: the run
        // fails, the others go on.
        return failedRun(e.what(), scenario, item.id, p_planned.seed);
    }
}

// ----------------------------------------------------------------------------
RunReport playExperiment(Experiment const& p_experiment,
                         ExperimentOptions const& p_options)
{
    RunReport report;
    report.experiment = p_experiment.id;
    std::size_t const count = p_options.runs.size();
    report.runs.resize(count);
    std::mutex lock;
    std::size_t workers =
        p_options.jobs != 0U
            ? p_options.jobs
            : std::max(1U, std::thread::hardware_concurrency());
    workers = std::min(workers, count);
    // One OpenGL context, current on this thread: the views stay on it.
    if (workers <= 1U || p_options.watch)
    {
        for (std::size_t k = 0; k < count; ++k)
        {
            report.runs[k] =
                playPlanned(p_experiment, p_options, p_options.runs[k], lock);
            if (p_options.recorded)
            {
                p_options.recorded(report.runs[k]);
            }
        }
        return report;
    }

    // Each worker takes the next run to play; the records are given to
    // `recorded` in the order of the runs, as soon as the runs before are done.
    std::atomic<std::size_t> next{ 0U };
    std::vector<bool> done(count, false);
    std::size_t given = 0U;
    auto work = [&]()
    {
        for (std::size_t k = next++; k < count; k = next++)
        {
            RunRecord record =
                playPlanned(p_experiment, p_options, p_options.runs[k], lock);
            std::lock_guard const guard(lock);
            report.runs[k] = std::move(record);
            done[k] = true;
            for (; given < count && done[given]; ++given)
            {
                if (p_options.recorded)
                {
                    p_options.recorded(report.runs[given]);
                }
            }
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(workers);
    for (std::size_t w = 0; w < workers; ++w)
    {
        threads.emplace_back(work);
    }
    for (std::thread& thread : threads)
    {
        thread.join();
    }
    return report;
}

// ----------------------------------------------------------------------------
void playFactory(Factory& p_factory, Pacer const& p_pace)
{
    double const dt = HEADLESS_STEP.value();
    double host = 0.0;
    WallClock::time_point const start = WallClock::now();
    while (!p_factory.isFinished() && host < HEADLESS_TIMEOUT.value())
    {
        waitForPace(p_pace, 0.0, host + dt, start);
        p_factory.step(HEADLESS_STEP);
        host += dt;
    }
    p_factory.conclude();
}

// ----------------------------------------------------------------------------
void writeTrace(Simulation const& p_simulation, std::ostream& p_out)
{
    if (Story const* story = p_simulation.mission().story())
    {
        for (std::string const& line : story->log())
        {
            p_out << "  story  " << line << '\n';
        }
    }
    SkillScheduler const& skills = p_simulation.mission().skills();
    ResourceManager const& resources = p_simulation.cell().getResources();
    for (SkillRun const& run : skills.trace())
    {
        p_out << "  " << run.start << "  " << skills.name(run.skill) << "  "
              << toString(run.state);
        if (run.reason != SkillReason::None)
        {
            p_out << " (" << toString(run.reason);
            if (run.blocker != NO_RESOURCE)
            {
                p_out << ": " << resources.getName(run.blocker);
            }
            else if (!run.failure.code.empty())
            {
                p_out << ": " << run.failure.code;
            }
            p_out << ')';
            if (!run.failure.why.empty())
            {
                p_out << "  " << run.failure.why;
            }
        }
        p_out << "  (" << run.end - run.start << ")\n";
    }
    // The goals: which recipe or plan, and how it ended.
    Diagnostics const now = p_simulation.mission().getDiagnostics();
    for (Attempt const& attempt : now.attempts)
    {
        p_out << "  goal " << toString(attempt) << '\n';
    }
    // The plans of the PDDL planner: when, why, what.
    if (PlanExecutor const* planner = now.planner)
    {
        std::size_t index = 0U;
        for (PlanningRecord const& record : planner->history())
        {
            p_out << "  plan " << index++ << " at " << record.time << " ("
                  << record.cause << "): " << toString(record.result.status);
            for (GroundAction const& step : record.result.steps)
            {
                p_out << ' ' << toPddl(step);
            }
            p_out << '\n';
        }
        if (planner->state() == PlanState::Failed)
        {
            p_out << "  planner: " << toString(planner->state()) << ", "
                  << planner->failure() << '\n';
        }
    }
}

} // namespace robotik
