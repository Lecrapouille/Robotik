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

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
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
//! Reads a whole word as a number; false when it is none.
template <typename Number>
static bool toNumber(std::string_view p_word, Number& p_number)
{
    char const* const end = p_word.data() + p_word.size();
    Number number{};
    auto const [last, error] = std::from_chars(p_word.data(), end, number);
    bool const whole = error == std::errc{} && last == end;
    p_number = whole ? number : p_number;
    return whole;
}

// -----------------------------------------------------------------------------
//! Reads the scenario path and the optional flags; nothing for a flag that is
//! not known, or a value that does not fit it.
static std::optional<Options> parse(std::span<char* const> p_words)
{
    Options options;
    // The flags alone, then those that take the next word.
    std::map<std::string_view, bool*> const flags{
        { "--check", &options.check },
        { "--tools", &options.tools },
        { "--trace", &options.trace },
        { "--keep-failures", &options.keep_failures }
    };
    using Take = std::function<bool(std::string const&)>;
    auto const pathOf = [](std::filesystem::path& p_path)
    {
        return Take(
            [&p_path](std::string const& p_word)
            {
                p_path = p_word;
                return true;
            });
    };
    std::map<std::string_view, Take> const values{
        { "--seed",
          [&](std::string const& p_word)
          { return toNumber(p_word, options.seed.emplace()); } },
        { "--external",
          [&](std::string const& p_word)
          { return toNumber(p_word, options.external.emplace()); } },
        { "--jobs",
          [&](std::string const& p_word)
          { return toNumber(p_word, options.jobs); } },
        { "--report", pathOf(options.report) },
        { "--flowshop", pathOf(options.flowshop) },
        { "--only-failed", pathOf(options.only_failed) },
        { "--llm",
          [&](std::string const& p_word)
          {
              options.llm = p_word;
              return true;
          } },
        { "--input",
          [&](std::string const& p_word)
          {
              std::size_t const equal = p_word.find('=');
              if (equal == std::string::npos || equal == 0U)
              {
                  return false;
              }
              options.inputs[p_word.substr(0U, equal)] =
                  p_word.substr(equal + 1U);
              return true;
          } }
    };

    // Read the words in order: a known option, else the file, once.
    for (std::size_t i = 0U; i < p_words.size(); ++i)
    {
        std::string const word = p_words[i];
        bool const more = i + 1U < p_words.size();
        if (auto const flag = flags.find(word); flag != flags.end())
        {
            *flag->second = true;
        }
        else if (auto const value = values.find(word);
                 value != values.end() && more)
        {
            if (!value->second(p_words[++i]))
            {
                return std::nullopt;
            }
        }
        else if (word == "--real-time")
        {
            // An optional factor: 2 runs twice as fast as the wall clock.
            options.pace = { robotik::Pacer::Mode::RealTime, 1.0 };
            if (more && toNumber(p_words[i + 1U], options.pace.factor))
            {
                ++i;
            }
            if (!(options.pace.factor > 0.0))
            {
                return std::nullopt;
            }
        }
        else if (options.file.empty())
        {
            options.file = word;
        }
        else
        {
            return std::nullopt;
        }
    }
    return options.file.empty() ? std::nullopt : std::optional(options);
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

    // What was measured: each operation and how much it varies.
    std::cout << "flowshop: " << graph.operations.size() << " operations, "
              << graph.places.size() << " places, from " << runs.size()
              << " runs\n";
    for (robotik::EventGraph::Operation const& op : graph.operations)
    {
        std::cout << "  " << op.name << "  " << seconds(op.duration) << " (+/- "
                  << seconds(op.deviation) << ", " << op.runs << " runs)\n";
    }

    // Three answers: a deadlock, a cycle with what limits it, or no
    // repetition.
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

    // The graph, for the Petri net editor.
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
//! Prints why a run cannot go on.
//! @return False, for the caller to return.
static bool refuse(std::string const& p_why)
{
    std::cerr << p_why << '\n';
    return false;
}

// -----------------------------------------------------------------------------
//! @return True when the options go with the kind of the file.
static bool
optionsFit(Options const& p_options, bool p_factory, bool p_experiment)
{
    struct Rule
    {
        bool broken;
        char const* why;
    };
    Rule const rules[] = {
        { p_options.external && p_factory,
          "--external plays a scenario or the runs of an experiment, not a "
          "factory" },
        { (!p_options.only_failed.empty() || p_options.keep_failures) &&
              !p_experiment,
          "--only-failed and --keep-failures play the runs of an experiment" },
        { !p_options.inputs.empty() && (p_factory || p_experiment),
          "--input gives the inputs of one scenario, not of an experiment nor "
          "a factory" },
        { !p_options.llm.empty() && p_factory,
          "--llm chooses the model of a scenario or an experiment, not of a "
          "factory" },
        { p_options.tools && (p_factory || p_experiment),
          "--tools reads one scenario, not an experiment nor a factory" },
        { p_options.check && (p_factory || p_experiment),
          "--check reads one scenario, not an experiment nor a factory" },
    };
    for (Rule const& rule : rules)
    {
        if (rule.broken)
        {
            return refuse(std::string(s_program) + ": " + rule.why);
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Prints how many cases an experiment made.
static void printGenerations(robotik::Experiment const& p_experiment)
{
    for (robotik::Experiment::Generation const& made : p_experiment.generations)
    {
        std::cout << made.case_id << ": " << made.combinations
                  << (made.strategy == "random" ? " draws, "
                                                : " combinations, ")
                  << made.refused << " refused by the constraints, "
                  << made.cases << " cases (" << made.strategy << ")\n";
    }
}

// -----------------------------------------------------------------------------
//! @return The runs to play: every run, or those that failed in a report.
static robotik::Result<std::vector<robotik::ExperimentRun>>
runsOf(robotik::Experiment const& p_experiment, Options const& p_options)
{
    if (p_options.only_failed.empty())
    {
        return robotik::planRuns(p_experiment, p_options.seed);
    }
    auto failed = robotik::readFailedRuns(p_experiment, p_options.only_failed);
    if (failed && failed.value().empty())
    {
        std::cout << p_options.only_failed.string()
                  << ": no failed run to play again\n";
    }
    return failed;
}

// -----------------------------------------------------------------------------
//! Plays the runs of an experiment in another simulator (--external).
static std::optional<std::vector<robotik::RunRecord>>
playRunsOutside(robotik::Experiment const& p_experiment,
                std::vector<robotik::ExperimentRun> const& p_runs,
                Options const& p_options)
{
    std::vector<robotik::ExternalRun> played;
    for (robotik::ExperimentRun const& planned : p_runs)
    {
        robotik::ExperimentCase item =
            robotik::caseOf(p_experiment, planned).take();
        std::string const scenario = item.scenario.stem().string();
        played.push_back(robotik::ExternalRun{
            item.id,
            scenario,
            planned.seed,
            item.inputs,
            [&p_experiment, &p_options, item]()
            { return robotik::openCase(p_experiment, item, p_options.llm); } });
    }
    return playExternal(std::move(played),
                        p_experiment.metrics,
                        p_options.trace,
                        *p_options.external);
}

// -----------------------------------------------------------------------------
//! Plays the runs of an experiment here. Each run loads its plugin and reads
//! its files again: a case never inherits the world nor the plugin state of
//! the previous one.
static std::vector<robotik::RunRecord>
playRunsHere(robotik::Experiment const& p_experiment,
             std::vector<robotik::ExperimentRun> p_runs,
             Options const& p_options)
{
    robotik::ExperimentOptions played{ .runs = std::move(p_runs),
                                       .llm = p_options.llm,
                                       .pace = p_options.pace,
                                       .log = &std::cout,
                                       .recorded = printRecord,
                                       .jobs = p_options.jobs,
                                       .watch = s_watch };
    if (p_options.trace)
    {
        // One run at a time: each trace follows the line of its run.
        played.jobs = 1U;
        played.finished = [](robotik::Simulation const& p_simulation)
        { robotik::writeTrace(p_simulation, std::cout); };
    }
    return robotik::playExperiment(p_experiment, played).runs;
}

// -----------------------------------------------------------------------------
//! Plays an experiment and fills the report.
//! @return False when it could not be played (the reason is printed).
static bool runExperiment(Options const& p_options,
                          robotik::RunReport& p_report)
{
    robotik::Result<robotik::Experiment> loaded =
        robotik::loadExperiment(p_options.file);
    if (!loaded)
    {
        return refuse(loaded.error());
    }
    robotik::Experiment const experiment = loaded.take();
    p_report.experiment = experiment.id;
    printGenerations(experiment);
    auto runs = runsOf(experiment, p_options);
    if (!runs)
    {
        return refuse(runs.error());
    }
    if (p_options.external)
    {
        auto records = playRunsOutside(experiment, runs.value(), p_options);
        if (!records)
        {
            return false;
        }
        p_report.runs = std::move(*records);
    }
    else
    {
        p_report.runs = playRunsHere(experiment, runs.take(), p_options);
    }
    if (!p_options.keep_failures)
    {
        return true;
    }
    auto const kept = robotik::keepFailures(experiment, p_report);
    if (!kept)
    {
        return refuse(kept.error());
    }
    std::cout << "regressions: " << kept.value() << " run(s) added to "
              << experiment.regressions.string() << '\n';
    return true;
}

// -----------------------------------------------------------------------------
//! Plays one scenario in another simulator (--external).
//! @return False when it could not be played (the reason is printed).
static bool runScenarioOutside(Options const& p_options,
                               robotik::RunReport& p_report)
{
    auto records = playExternal(
        { robotik::ExternalRun{ "default",
                                p_options.file.stem().string(),
                                p_options.seed,
                                p_options.inputs,
                                [&p_options]()
                                {
                                    return robotik::openScenario(
                                        p_options.file, choicesOf(p_options));
                                } } },
        { "time" },
        true,
        *p_options.external,
        p_options.flowshop);
    if (!records)
    {
        return false;
    }
    p_report.runs = std::move(*records);
    p_report.experiment = p_report.runs.front().scenario;
    return true;
}

// -----------------------------------------------------------------------------
//! Plays one scenario here.
//! @return False when it could not be played (the reason is printed).
static bool runScenarioHere(Options const& p_options,
                            robotik::RunReport& p_report)
{
    auto opened = robotik::openScenario(p_options.file, choicesOf(p_options));
    if (!opened)
    {
        return refuse(opened.error());
    }
    // Let go before the simulation (declared after it).
    std::shared_ptr<void> const watching =
        s_watch ? s_watch(opened.value()) : nullptr;
    if (auto seen = opened.value().simulation().mission().checkPictures();
        !seen)
    {
        return refuse(seen.error());
    }
    robotik::Simulation const& simulation = opened.value().simulation();
    p_report.experiment = simulation.scenario().mission.id;
    p_report.runs.push_back(robotik::playRun(
        opened.value(),
        { .seed = p_options.seed, .pace = p_options.pace, .log = &std::cout }));
    // A scenario alone always prints what it did.
    robotik::writeTrace(simulation, std::cout);
    if (!p_options.flowshop.empty())
    {
        chronometer(simulation, p_options.flowshop);
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Plays one scenario, fills the report and prints its checks.
//! @return False when it could not be played (the reason is printed).
static bool runScenario(Options const& p_options, robotik::RunReport& p_report)
{
    bool const played = p_options.external
                            ? runScenarioOutside(p_options, p_report)
                            : runScenarioHere(p_options, p_report);
    if (!played)
    {
        return false;
    }
    for (robotik::Check const& check : p_report.runs.back().checks)
    {
        std::cout << '[' << robotik::toString(check.verdict) << "] "
                  << check.text << "  (" << check.detail << ")\n";
    }
    return true;
}

// -----------------------------------------------------------------------------
//! Plays the file of the command line.
//! @return The exit code.
static int play(Options const& p_options)
{
    bool const factory =
        robotik::fileRole(p_options.file) == robotik::FileRole::Factory;
    bool const experiment = robotik::isExperiment(p_options.file);
    if (!optionsFit(p_options, factory, experiment))
    {
        return 1;
    }
    if (p_options.tools)
    {
        return printTools(p_options);
    }
    if (p_options.check)
    {
        return checkScenario(p_options);
    }
    if (factory)
    {
        return runFactory(p_options);
    }
    robotik::RunReport report;
    if (!(experiment ? runExperiment(p_options, report)
                     : runScenario(p_options, report)))
    {
        return 1;
    }
    robotik::writeText(report, std::cout);
    if (!p_options.report.empty())
    {
        std::ofstream file(p_options.report);
        robotik::writeJson(report, file);
        std::cout << "report: " << p_options.report.string() << '\n';
    }
    if (!std::ranges::all_of(report.runs,
                             [](robotik::RunRecord const& p_record)
                             { return p_record.error.empty(); }))
    {
        return 1;
    }
    return robotik::passed(report) ? 0 : 2;
}

// -----------------------------------------------------------------------------
int robotik::host::runHeadless(int argc,
                               char** argv,
                               char const* p_program,
                               robotik::Watcher p_watch)
{
    s_program = p_program;
    s_watch = std::move(p_watch);
    std::optional<Options> const options =
        parse(std::span<char* const>(argv, static_cast<std::size_t>(argc))
                  .subspan(1U));
    if (!options)
    {
        usage();
        return 1;
    }
    try
    {
        return play(*options);
    }
    catch (std::exception const& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
