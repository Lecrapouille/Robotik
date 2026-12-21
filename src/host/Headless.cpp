// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Headless.cpp
//! Runs a scenario, every case of an experiment, or a factory (several
//! cells joined by buffers), without a window. With --external, another
//! simulator plays the scenario, or the runs of the experiment one after the
//! other, through a TCP port (doc/reference/10-external-simulator.md).
//!
//! Exit code: 0 when every run passed its assertions, 2 when one failed, 1
//! when a file or a plugin could not be loaded.
// ****************************************************************************

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Package/EventGraph.hpp"
#include "RobotIK/Simulation/Package/ExternalRuns.hpp"
#include "RobotIK/Simulation/Package/Factory.hpp"
#include "RobotIK/Simulation/Package/Liveness.hpp"
#include "RobotIK/Simulation/Package/Play.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginSession.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Scenario/Experiment.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include "RobotIK/Hal/Pacer.hpp"

#include "Compages/Core/Units.hpp"

#include "ExternalServer.hpp"
#include "Headless.hpp"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <vector>

//! Command line of robotik-run.
struct Options
{
    std::filesystem::path file;
    std::optional<std::uint64_t> seed;
    std::filesystem::path report;
    bool trace = false;
    //! How fast the runs go: as fast as possible by default; --real-time
    //! follows the wall clock (hardware in the loop, a demo to watch).
    robotik::Pacer pace;
    //! --external: the TCP port on which another simulator plays the
    //! scenario or the runs of the experiment (0: one the system chooses).
    std::optional<unsigned short> external;
    //! --input name=value: the values of inputs of the scenario.
    std::map<std::string, std::string, std::less<>> inputs;
    //! --only-failed report.json: play again the failed runs of a report.
    std::filesystem::path only_failed;
    //! --keep-failures: add the failed runs to the regressions file.
    bool keep_failures = false;
    //! --jobs N: the runs of an experiment played at the same time (0: one
    //! per core).
    std::size_t jobs = 1;
    //! --flowshop out.json: measure the cycle time of the run and write
    //! its event graph for TimedPetriNetEditor.
    std::filesystem::path flowshop;
    //! --check: look for a blocking of the GRAFCET instead of a run.
    bool check = false;
    //! --tools: print the tools of the dialog instead of a run.
    bool tools = false;
    //! --llm name: the language model of every dialog (local.llm.yaml of
    //! ~/.config/robotik/llms or data/llms), instead of the scenario's.
    std::string llm;
};

// -----------------------------------------------------------------------------
//! Program name in the messages: robotik-run, or robotik-sim --headless.
static char const* s_program = "robotik-run";
//! The view of each run (robotik-sim --headless), or empty.
static robotik::Watcher s_watch;

// -----------------------------------------------------------------------------
//! Prints the command line on the error stream.
static void usage()
{
    std::cerr << "usage: " << s_program
              << " <x.scenario.yaml | x.rl.yaml | "
                 "x.experiment.yaml | x.factory.yaml> [--seed N]\n"
                 "        [--report report.json] [--trace]\n"
                 "        [--real-time [factor]]\n"
                 "        [--input name=value]... [--llm name]\n"
                 "        [--only-failed report.json] "
                 "[--keep-failures] [--jobs N]\n"
                 "        [--external port] [--flowshop graph.json]\n"
                 "   or: "
              << s_program << " <x.scenario.yaml> --check\n"
              << "   or: " << s_program << " <x.scenario.yaml> --tools\n";
}

// -----------------------------------------------------------------------------
//! Reads the scenario path and the optional flags.
static std::optional<Options> parse(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        std::string const argument = argv[i];
        if (argument == "--seed" && i + 1 < argc)
        {
            options.seed = std::stoull(argv[++i]);
        }
        else if (argument == "--report" && i + 1 < argc)
        {
            options.report = argv[++i];
        }
        else if (argument == "--check")
        {
            options.check = true;
        }
        else if (argument == "--tools")
        {
            options.tools = true;
        }
        else if (argument == "--flowshop" && i + 1 < argc)
        {
            options.flowshop = argv[++i];
        }
        else if (argument == "--external" && i + 1 < argc)
        {
            unsigned long const port = std::stoul(argv[++i]);
            if (port > 65535UL)
            {
                return std::nullopt;
            }
            options.external = static_cast<unsigned short>(port);
        }
        else if (argument == "--llm" && i + 1 < argc)
        {
            options.llm = argv[++i];
        }
        else if (argument == "--input" && i + 1 < argc)
        {
            std::string const pair = argv[++i];
            std::size_t const equal = pair.find('=');
            if (equal == std::string::npos || equal == 0U)
            {
                return std::nullopt;
            }
            options.inputs[pair.substr(0U, equal)] = pair.substr(equal + 1U);
        }
        else if (argument == "--only-failed" && i + 1 < argc)
        {
            options.only_failed = argv[++i];
        }
        else if (argument == "--keep-failures")
        {
            options.keep_failures = true;
        }
        else if (argument == "--jobs" && i + 1 < argc)
        {
            options.jobs = std::stoul(argv[++i]);
        }
        else if (argument == "--trace")
        {
            options.trace = true;
        }
        else if (argument == "--real-time")
        {
            // An optional factor: 2 runs twice as fast as the wall clock.
            options.pace = { robotik::Pacer::Mode::RealTime, 1.0 };
            if (i + 1 < argc)
            {
                char* end = nullptr;
                double const factor = std::strtod(argv[i + 1], &end);
                if (end != argv[i + 1] && *end == '\0')
                {
                    if (!(factor > 0.0))
                    {
                        return std::nullopt;
                    }
                    options.pace.factor = factor;
                    ++i;
                }
            }
        }
        else if (options.file.empty())
        {
            options.file = argument;
        }
        else
        {
            return std::nullopt;
        }
    }
    if (options.file.empty())
    {
        return std::nullopt;
    }
    return options;
}

// ----------------------------------------------------------------------------
//! A duration measured by the chronometer, to the hundredth of a second: the
//! steps of the simulation leave errors of 1e-12 s.
static std::string seconds(robotik::Seconds p_duration)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.2f s", p_duration.value());
    return text;
}

// ----------------------------------------------------------------------------
//! The chronometer: builds the event graph of the finished run, prints its
//! cycle time and critical circuit, and writes it to @p p_file.
// ----------------------------------------------------------------------------
static void chronometer(robotik::Simulation const& p_simulation,
                        std::filesystem::path const& p_file)
{
    robotik::CellTiming const timing = robotik::measureCell(p_simulation.mission());
    std::vector<robotik::TimedRun> const& runs = timing.runs;
    robotik::EventGraph const& graph = timing.graph;
    robotik::CycleAnalysis const& cycle = timing.analysis;
    std::cout << "flowshop: " << graph.operations.size() << " operations, "
              << graph.places.size() << " places, from " << runs.size()
              << " runs\n";
    for (robotik::EventGraph::Operation const& op : graph.operations)
    {
        std::cout << "  " << op.name << "  " << seconds(op.duration) << " (+/- "
                  << seconds(op.deviation) << ", " << op.runs << " runs)\n";
    }
    if (!cycle.blocked.empty())
    {
        std::cout << "  blocked: a circuit without token:";
        for (std::size_t const op : cycle.blocked)
        {
            std::cout << ' ' << graph.operations[op].name;
        }
        std::cout << '\n';
    }
    else if (cycle.cycle)
    {
        std::cout << "  cycle " << seconds(*cycle.cycle) << " ("
                  << std::lround(3600.0 / cycle.cycle->value()) << " parts per hour)\n";
        std::cout << "  critical circuit:";
        for (std::size_t const place : cycle.critical)
        {
            robotik::EventGraph::Place const& p = graph.places[place];
            std::cout << ' ' << graph.operations[p.from].name << " -["
                      << p.resource << "]->";
        }
        if (!cycle.critical.empty())
        {
            std::cout << ' '
                      << graph.operations[graph.places[cycle.critical.front()].from].name;
        }
        std::cout << "\n  resources on it:";
        for (std::string const& resource : cycle.critical_resources)
        {
            std::cout << ' ' << resource;
        }
        std::cout << '\n';
        std::cout << "  bottleneck: "
                  << (cycle.bottleneck.empty()
                          ? "no resource alone: the order of the work"
                          : cycle.bottleneck)
                  << '\n';
    }
    else
    {
        std::cout << "  no cycle: nothing repeats in this run\n";
    }
    if (robotik::Result<void> written = robotik::writeEventGraph(graph, p_file);
        !written)
    {
        std::cerr << s_program << ": " << written.error() << '\n';
        return;
    }
    std::cout << "flowshop: " << p_file.string() << '\n';
}

// ----------------------------------------------------------------------------
//! Plays runs with another simulator, one after the other, until it quits or
//! leaves; prints each run when it is recorded.
//! @param p_flowshop Not empty: the event graph of each run recorded is
//!   written there (--flowshop).
//! @return The record of each run; nothing when the port cannot be opened.
// ----------------------------------------------------------------------------
static std::optional<std::vector<robotik::RunRecord>>
playExternal(std::vector<robotik::ExternalRun> p_runs,
             std::vector<std::string> p_metrics,
             bool p_trace,
             unsigned short p_port,
             std::filesystem::path const& p_flowshop = {})
{
    robotik::ExternalServer server;
    if (robotik::Result<void> listened = server.listen(p_port); !listened)
    {
        std::cerr << s_program << ": " << listened.error() << '\n';
        return std::nullopt;
    }
    robotik::ExternalRuns runs(
        std::move(p_runs),
        std::move(p_metrics),
        [p_trace, &p_flowshop](robotik::RunRecord const& p_record,
                               robotik::Simulation const* p_simulation)
        {
            if (p_trace && p_simulation != nullptr)
            {
                robotik::writeTrace(*p_simulation, std::cout);
            }
            if (!p_flowshop.empty() && p_simulation != nullptr)
            {
                chronometer(*p_simulation, p_flowshop);
            }
            if (!p_record.error.empty())
            {
                std::cerr << p_record.case_id << ": " << p_record.error << '\n';
            }
            std::cout << (p_record.passed ? "[PASS] " : "[FAIL] ")
                      << p_record.case_id << " seed=" << p_record.seed
                      << std::endl;
        });
    std::cerr << s_program << ": listening on port " << server.port()
              << std::endl;
    while (runs.running())
    {
        if (server.takeDisconnected())
        {
            runs.finish();
            break;
        }
        std::vector<std::string> const lines = server.receive();
        if (lines.empty())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        for (std::string const& line : lines)
        {
            std::string const answer = runs.handle(line);
            if (!runs.running())
            {
                break;
            }
            if (!answer.empty())
            {
                server.send(answer);
            }
        }
    }
    return runs.records();
}

// -----------------------------------------------------------------------------
//! Runs a factory until its job is done, its timeout or the safety net.
//! @return The exit code: 0 passed, 2 failed, 1 a load error.
static int runFactory(Options const& p_options)
{
    if (p_options.seed || !p_options.report.empty())
    {
        std::cerr << "a factory takes neither --seed nor --report: each "
                     "cell runs with the seed of its scenario\n";
        return 1;
    }
    robotik::Result<robotik::Factory> opened =
        robotik::Factory::open(p_options.file);
    if (!opened)
    {
        std::cerr << opened.error() << '\n';
        return 1;
    }
    robotik::Factory& factory = opened.value();
    robotik::playFactory(factory, p_options.pace);
    for (robotik::Check const& check : factory.getChecks())
    {
        std::cout << '[' << robotik::toString(check.verdict) << "] "
                  << check.text << "  (" << check.detail << ")\n";
    }
    robotik::Metrics const metrics = factory.getMetrics();
    std::cout << "factory " << factory.getDesc().id << ": "
              << factory.getOutcome() << " at "
              << factory.getTime().value() << " s\n";
    for (std::string const& name : metrics.names())
    {
        std::cout << "  " << name << " = " << metrics.get(name).value_or(0.0)
                  << '\n';
    }
    std::cout << (factory.isPassed() ? "[PASS] " : "[FAIL] ")
              << factory.getDesc().id << std::endl;
    return factory.isPassed() ? 0 : 2;
}

// -----------------------------------------------------------------------------
//! The inputs and the language model of the command line.
static robotik::ScenarioChoices choicesOf(Options const& p_options)
{
    return { .inputs = p_options.inputs, .llm = p_options.llm };
}

// -----------------------------------------------------------------------------
//! Prints the result of one run of an experiment as soon as it is recorded.
static void printRecord(robotik::RunRecord const& p_record)
{
    if (!p_record.error.empty())
    {
        std::cerr << p_record.case_id << ": " << p_record.error << '\n';
    }
    std::cout << (p_record.passed ? "[PASS] " : "[FAIL] ") << p_record.case_id
              << " seed=" << p_record.seed << std::endl;
}

// -----------------------------------------------------------------------------
//! --check: loads the scenario without running it and looks for a
//! situation where its GRAFCET blocks.
//! @return 0 when it cannot block, 2 when it can, 1 when it does not load.
static int checkScenario(Options const& p_options)
{
    auto opened = robotik::StandaloneSimulation::openPlugin(p_options.file);
    if (!opened)
    {
        std::cerr << opened.error() << '\n';
        return 1;
    }
    robotik::Result<robotik::LivenessReport> checked =
        robotik::checkLiveness(opened.value().simulation().mission());
    if (!checked)
    {
        std::cout << "check: " << checked.error() << '\n';
        return 0;
    }
    robotik::LivenessReport const& report = checked.value();
    std::cout << "check: " << report.situations << " situations"
              << (report.complete ? "" : " (stopped at the limit)") << '\n';
    if (!report.free_inputs.empty())
    {
        std::cout << "  inputs taken as free:";
        for (std::string const& input : report.free_inputs)
        {
            std::cout << ' ' << input;
        }
        std::cout << '\n';
    }
    for (robotik::LivenessReport::Blocking const& blocking : report.blockings)
    {
        std::cout << "  BLOCKED after:\n";
        for (std::string const& event : blocking.trace)
        {
            std::cout << "    " << event << '\n';
        }
        for (std::string const& wait : blocking.waits)
        {
            std::cout << "  " << wait << '\n';
        }
    }
    for (std::string const& transition : report.never_fired)
    {
        std::cout << "  never fires: " << transition << '\n';
    }
    if (!report.blockings.empty())
    {
        std::cout << "check: the GRAFCET can block\n";
        return 2;
    }
    std::cout << "check: no blocking"
              << (report.complete ? "" : " among the situations explored")
              << '\n';
    return 0;
}

// -----------------------------------------------------------------------------
//! --tools: loads the scenario without running it and prints the tools of
//! its dialog, as the language model receives them.
//! @return 0, or 1 when it does not load or has no dialog.
static int printTools(Options const& p_options)
{
    auto opened = robotik::openScenario(p_options.file, choicesOf(p_options));
    if (!opened)
    {
        std::cerr << opened.error() << '\n';
        return 1;
    }
    robotik::SimulatedMission const& mission =
        opened.value().simulation().mission();
    robotik::MissionDialog const* dialog = mission.findDialog();
    if (dialog == nullptr)
    {
        std::cerr << p_options.file.string() << ": no dialog: section\n";
        return 1;
    }
    for (robotik::ToolSpec const& tool : dialog->getOfferedTools(mission))
    {
        std::cout << tool.name << ": " << tool.description << '\n';
        for (robotik::ParamSpec const& param : tool.params)
        {
            std::cout << "  " << param.name << " ("
                      << robotik::toString(param.type);
            if (!param.unit.empty())
            {
                std::cout << ", " << param.unit;
            }
            if (!param.kind.empty())
            {
                std::cout << ", " << param.kind;
            }
            std::cout << (param.required ? "" : ", optional") << ')';
            if (param.fallback)
            {
                std::cout << " = " << *param.fallback;
            }
            if (!param.description.empty())
            {
                std::cout << ": " << param.description;
            }
            std::cout << '\n';
            if (!param.choices.empty())
            {
                std::cout << "    one of:";
                for (std::string const& choice : param.choices)
                {
                    std::cout << ' ' << choice;
                }
                std::cout << '\n';
            }
            if (!param.question.empty())
            {
                std::cout << "    asks: " << param.question << '\n';
            }
        }
    }
    std::cout << "\nWhat the model knows now:\n"
              << dialog->describe(mission) << '\n';
    return 0;
}

// -----------------------------------------------------------------------------
int robotik::host::runHeadless(int argc,
                               char** argv,
                               char const* p_program,
                               robotik::Watcher p_watch)
{
    s_program = p_program;
    s_watch = std::move(p_watch);
    std::optional<Options> const options = parse(argc, argv);
    if (!options)
    {
        usage();
        return 1;
    }

    try
    {
        bool const factory =
            robotik::fileRole(options->file) == robotik::FileRole::Factory;
        if (options->external && factory)
        {
            std::cerr << s_program << ": --external plays a scenario or the "
                         "runs of an experiment, not a factory\n";
            return 1;
        }
        if ((!options->only_failed.empty() || options->keep_failures) &&
            !robotik::isExperiment(options->file))
        {
            std::cerr << s_program << ": --only-failed and --keep-failures "
                         "play the runs of an experiment\n";
            return 1;
        }
        if (!options->inputs.empty() &&
            (factory || robotik::isExperiment(options->file)))
        {
            std::cerr << s_program << ": --input gives the inputs of one "
                         "scenario, not of an experiment nor a factory\n";
            return 1;
        }
        if (!options->llm.empty() && factory)
        {
            std::cerr << s_program << ": --llm chooses the model of a "
                         "scenario or an experiment, not of a factory\n";
            return 1;
        }
        if (options->tools)
        {
            if (factory || robotik::isExperiment(options->file))
            {
                std::cerr << s_program << ": --tools reads one scenario, not "
                             "an experiment nor a factory\n";
                return 1;
            }
            return printTools(*options);
        }
        if (options->check)
        {
            if (factory || robotik::isExperiment(options->file))
            {
                std::cerr << s_program << ": --check reads one scenario, not "
                             "an experiment nor a factory\n";
                return 1;
            }
            return checkScenario(*options);
        }
        if (factory)
        {
            return runFactory(*options);
        }
        robotik::RunReport report;

        if (robotik::isExperiment(options->file))
        {
            robotik::Result<robotik::Experiment> loaded =
                robotik::loadExperiment(options->file);
            if (!loaded)
            {
                std::cerr << loaded.error() << '\n';
                return 1;
            }
            robotik::Experiment const experiment = loaded.take();
            report.experiment = experiment.id;
            for (robotik::Experiment::Generation const& made :
                 experiment.generations)
            {
                std::cout << made.case_id << ": " << made.combinations
                          << (made.strategy == "random" ? " draws, "
                                                        : " combinations, ")
                          << made.refused << " refused by the constraints, "
                          << made.cases << " cases (" << made.strategy << ")\n";
            }
            std::vector<robotik::ExperimentRun> runs;
            if (!options->only_failed.empty())
            {
                robotik::Result<std::vector<robotik::ExperimentRun>> failed =
                    robotik::readFailedRuns(experiment, options->only_failed);
                if (!failed)
                {
                    std::cerr << failed.error() << '\n';
                    return 1;
                }
                runs = failed.take();
                if (runs.empty())
                {
                    std::cout << options->only_failed.string()
                              << ": no failed run to play again\n";
                }
            }
            else
            {
                runs = robotik::planRuns(experiment, options->seed);
            }
            if (options->external)
            {
                std::vector<robotik::ExternalRun> played;
                for (robotik::ExperimentRun const& planned : runs)
                {
                    robotik::ExperimentCase item =
                        robotik::caseOf(experiment, planned).take();
                    std::string const scenario = item.scenario.stem().string();
                    played.push_back(robotik::ExternalRun{
                        item.id,
                        scenario,
                        planned.seed,
                        item.inputs,
                        [&experiment, &options, item]()
                        { return robotik::openCase(experiment, item, options->llm); } });
                }
                std::optional<std::vector<robotik::RunRecord>> records =
                    playExternal(std::move(played),
                                 experiment.metrics,
                                 options->trace,
                                 *options->external);
                if (!records)
                {
                    return 1;
                }
                report.runs = std::move(*records);
            }
            else
            {
                // Each run loads its plugin and reads its files again: a
                // case never inherits the world nor the plugin state of the
                // previous one.
                // With --trace, one run at a time: each trace follows the line
                // of its run.
                robotik::ExperimentOptions played{ .runs = std::move(runs),
                                                   .llm = options->llm,
                                                   .pace = options->pace,
                                                   .log = &std::cout,
                                                   .recorded = printRecord,
                                                   .jobs = options->trace ? 1U : options->jobs,
                                                   .watch = s_watch };
                if (options->trace)
                {
                    played.finished = [](robotik::Simulation const& p_simulation)
                    { robotik::writeTrace(p_simulation, std::cout); };
                }
                report.runs = robotik::playExperiment(experiment, played).runs;
            }
            if (options->keep_failures)
            {
                robotik::Result<std::size_t> const kept =
                    robotik::keepFailures(experiment, report);
                if (!kept)
                {
                    std::cerr << kept.error() << '\n';
                    return 1;
                }
                std::cout << "regressions: " << kept.value()
                          << " run(s) added to "
                          << experiment.regressions.string() << '\n';
            }
        }
        else
        {
            // The inputs and the model given on the command line.
            auto const openScenario = [&options]()
            { return robotik::openScenario(options->file, choicesOf(*options)); };
            std::string const scenario = options->file.stem().string();
            if (options->external)
            {
                std::optional<std::vector<robotik::RunRecord>> records =
                    playExternal({ robotik::ExternalRun{ "default",
                                                         scenario,
                                                         options->seed,
                                                         options->inputs,
                                                         openScenario } },
                                 { "time" },
                                 true,
                                 *options->external,
                                 options->flowshop);
                if (!records)
                {
                    return 1;
                }
                report.runs = std::move(*records);
                report.experiment = report.runs.front().scenario;
            }
            else
            {
                auto opened = openScenario();
                if (!opened)
                {
                    std::cerr << opened.error() << '\n';
                    return 1;
                }
                // Let go before the simulation (declared after it).
                std::shared_ptr<void> const watching =
                    s_watch ? s_watch(opened.value()) : nullptr;
                if (auto seen = opened.value().simulation().mission().checkPictures(); !seen)
                {
                    std::cerr << seen.error() << '\n';
                    return 1;
                }
                robotik::Simulation const& simulation =
                    opened.value().simulation();
                report.experiment = simulation.scenario().mission.id;
                report.runs.push_back(robotik::playRun(
                    opened.value(),
                    { .seed = options->seed, .pace = options->pace, .log = &std::cout }));
                // A scenario alone always prints what it did.
                robotik::writeTrace(simulation, std::cout);
                if (!options->flowshop.empty())
                {
                    chronometer(simulation, options->flowshop);
                }
            }
            for (robotik::Check const& check : report.runs.back().checks)
            {
                std::cout << '[' << robotik::toString(check.verdict) << "] "
                          << check.text << "  (" << check.detail << ")\n";
            }
        }

        robotik::writeText(report, std::cout);
        if (!options->report.empty())
        {
            std::ofstream file(options->report);
            robotik::writeJson(report, file);
            std::cout << "report: " << options->report.string() << '\n';
        }
        for (robotik::RunRecord const& record : report.runs)
        {
            if (!record.error.empty())
            {
                return 1;
            }
        }
        return robotik::passed(report) ? 0 : 2;
    }
    catch (std::exception const& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
