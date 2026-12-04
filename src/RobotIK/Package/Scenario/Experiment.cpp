// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Package/Scenario/Experiment.hpp"

#include "RobotIK/Package/Scenario/FileRole.hpp"
#include "RobotIK/Package/Scenario/PackagePath.hpp"

#include <algorithm>
#include <fstream>

namespace robotik
{

// -----------------------------------------------------------------------------
/// Reads the inject_fault steps that prepare one experiment case.
static Result<void> readSetup(ExperimentCase& p_case, ConfigNode const& p_setup)
{
    for (ConfigNode const& step : p_setup.items())
    {
        ROBOTIK_TRY(step.checkKeys({ "inject_fault" }, "setup"));
        ConfigNode const& fault = step.at("inject_fault");
        if (!fault.isMap())
        {
            return failure("setup steps are inject_fault: { resource, at, "
                           "action } or { resource, rate }");
        }
        ROBOTIK_TRY(fault.checkKeys({ "resource", "rate", "action", "at" },
                                    "inject_fault"));
        std::string resource = fault.text("resource");
        if (resource.empty())
        {
            return failure("inject_fault needs a resource");
        }
        if (fault.has("rate"))
        {
            double rate = 0.0;
            ROBOTIK_TRY_ASSIGN(rate, fault.number("rate", 0.0));
            p_case.random_faults.push_back(
                { std::move(resource), Frequency(rate) });
            continue;
        }
        std::string const action = fault.text("action", "disable");
        if (action != "disable" && action != "restore")
        {
            return failure("inject_fault action must be disable or restore");
        }
        double at = 0.0;
        ROBOTIK_TRY_ASSIGN(at, fault.number("at", 0.0));
        p_case.faults.push_back(
            { Seconds(at), std::move(resource), action == "disable" });
    }
    return success();
}

// -----------------------------------------------------------------------------
/// Reads a map of input values: @c { name: value }.
static Result<std::map<std::string, std::string, std::less<>>>
readInputValues(ConfigNode const& p_node, std::string const& p_where)
{
    std::map<std::string, std::string, std::less<>> values;
    if (!p_node.isNull() && !p_node.isMap())
    {
        return failure(p_where + " takes a map: { name: value }");
    }
    for (auto const& [name, value] : p_node.entries())
    {
        if (!value.isScalar())
        {
            return failure(p_where + "." + name + " is a text or a number");
        }
        values.emplace(name, value.scalar());
    }
    return values;
}

// -----------------------------------------------------------------------------
/// True when @p_experiment has a case @p_id.
static bool hasCase(Experiment const& p_experiment, std::string_view p_id)
{
    return std::ranges::any_of(p_experiment.cases,
                               [&](ExperimentCase const& p_case)
                               { return p_case.id == p_id; });
}

// -----------------------------------------------------------------------------
/// Reads a list of runs: @c { case, seed, inputs } each.
static Result<std::vector<ExperimentRun>>
readRuns(Experiment const& p_experiment,
         ConfigNode const& p_node,
         std::string const& p_where)
{
    std::vector<ExperimentRun> runs;
    std::size_t number = 0U;
    for (ConfigNode const& item : p_node.items())
    {
        ++number;
        std::string const where = p_where + ", run " + std::to_string(number);
        ROBOTIK_TRY(item.checkKeys({ "case", "seed", "inputs" }, where));
        ExperimentRun run;
        run.case_id = item.text("case");
        if (!hasCase(p_experiment, run.case_id))
        {
            return failure(where + ": the experiment has no case '" +
                           run.case_id + "'");
        }
        if (item.has("seed"))
        {
            std::optional<double> const seed = item.at("seed").asNumber();
            if (!seed || *seed < 0.0)
            {
                return failure(where + ": seed is a non-negative integer");
            }
            run.seed = static_cast<std::uint64_t>(*seed);
        }
        ROBOTIK_TRY_ASSIGN(
            run.inputs, readInputValues(item.at("inputs"), where + ", inputs"));
        runs.push_back(std::move(run));
    }
    return runs;
}

// -----------------------------------------------------------------------------
/// Reads one case of the experiment.
static Result<ExperimentCase> readCase(Experiment const& p_experiment,
                                       std::filesystem::path const& p_root,
                                       ConfigNode const& p_item)
{
    ExperimentCase run;
    ROBOTIK_TRY(p_item.checkKeys(
        { "id", "scenario", "controller", "overrides", "setup", "inputs" },
        "case '" + p_item.text("id") + "'"));
    ROBOTIK_TRY(
        p_item.at("controller").checkKeys({ "behavior_tree" }, "controller"));
    run.id = p_item.text("id");
    ROBOTIK_TRY_ASSIGN(run.scenario,
                       packageFile(p_root, p_item.text("scenario")));
    if (run.id.empty() || run.scenario.empty())
    {
        return failure("every case needs an id and a scenario");
    }
    for (ExperimentCase const& known : p_experiment.cases)
    {
        if (known.id == run.id)
        {
            return failure("case '" + run.id + "' is declared twice");
        }
    }
    ROBOTIK_TRY_ASSIGN(
        run.behavior_tree,
        packageFile(p_root, p_item.at("controller").text("behavior_tree")));
    for (auto const& [path, value] : p_item.at("overrides").entries())
    {
        run.overrides.emplace_back(path, value);
    }
    ROBOTIK_TRY_ASSIGN(
        run.inputs,
        readInputValues(p_item.at("inputs"), "case '" + run.id + "', inputs"));
    if (Result<void> const setup = readSetup(run, p_item.at("setup")); !setup)
    {
        return failure("case '" + run.id + "': " + setup.error());
    }
    return run;
}

// -----------------------------------------------------------------------------
/// Reads the experiment section; errors are prefixed by the caller.
static Result<void> readExperiment(Experiment& p_experiment,
                                   ConfigNode const& p_document)
{
    Experiment& experiment = p_experiment;
    ConfigNode const& node = p_document.at("experiment");
    std::filesystem::path root;
    ROBOTIK_TRY_ASSIGN(root, packageRoot(experiment.file));
    if (!node.isMap())
    {
        return failure("no 'experiment:' section");
    }
    ROBOTIK_TRY(p_document.checkKeys({ "experiment" }, "file"));
    ROBOTIK_TRY(node.checkKeys({ "id",
                                 "description",
                                 "world",
                                 "seeds",
                                 "cases",
                                 "regressions",
                                 "evaluation" },
                               "experiment"));
    experiment.id = node.text("id");
    if (experiment.id.empty())
    {
        return failure("experiment.id is required");
    }
    experiment.description = node.text("description");
    ROBOTIK_TRY_ASSIGN(experiment.world, packageFile(root, node.text("world")));
    for (std::string const& seed : node.strings("seeds"))
    {
        std::optional<double> const value = ConfigNode(seed).asNumber();
        if (!value || *value < 0.0)
        {
            return failure("seeds must be non-negative integers");
        }
        experiment.seeds.push_back(static_cast<std::uint64_t>(*value));
    }
    if (!node.at("cases").isSequence())
    {
        return failure("cases must be a list");
    }
    for (ConfigNode const& item : node.at("cases").items())
    {
        ExperimentCase run;
        ROBOTIK_TRY_ASSIGN(run, readCase(experiment, root, item));
        experiment.cases.push_back(std::move(run));
    }
    if (experiment.cases.empty())
    {
        return failure("an experiment needs at least one case");
    }
    ConfigNode const& evaluation = node.at("evaluation");
    ROBOTIK_TRY(
        evaluation.checkKeys({ "assertions", "metrics" }, "evaluation"));
    ROBOTIK_TRY_ASSIGN(experiment.assertions,
                       readAssertions(evaluation.at("assertions")));
    experiment.metrics = evaluation.strings("metrics");
    ROBOTIK_TRY_ASSIGN(experiment.regressions,
                       packageFile(root, node.text("regressions")));
    if (experiment.regressions.empty())
    {
        return success();
    }
    if (fileRole(experiment.regressions) != FileRole::Regressions)
    {
        return failure("regressions: '" + node.text("regressions") +
                       "' is not a x.regressions.yaml file");
    }
    // Declared before the first failure: the file comes later.
    if (!std::filesystem::exists(experiment.regressions))
    {
        return success();
    }
    ConfigNode document;
    ROBOTIK_TRY_ASSIGN(document, ConfigNode::load(experiment.regressions));
    ROBOTIK_TRY(
        document.checkKeys({ "regressions" }, experiment.regressions.string()));
    ROBOTIK_TRY_ASSIGN(experiment.regression_runs,
                       readRuns(experiment,
                                document.at("regressions"),
                                experiment.regressions.string()));
    return success();
}

// -----------------------------------------------------------------------------
bool isExperiment(std::filesystem::path const& p_path)
{
    Result<ConfigNode> const document = ConfigNode::load(p_path);
    return document && document.value().has("experiment");
}

// -----------------------------------------------------------------------------
Result<Experiment> loadExperiment(std::filesystem::path const& p_path)
{
    Experiment experiment;
    experiment.file = std::filesystem::absolute(p_path).lexically_normal();
    ConfigNode document;
    ROBOTIK_TRY_ASSIGN(document, ConfigNode::load(experiment.file));
    if (Result<void> const read = readExperiment(experiment, document); !read)
    {
        return failure(experiment.file.string() + ": " + read.error());
    }
    return experiment;
}

// -----------------------------------------------------------------------------
Result<Scenario> scenarioOf(Experiment const& p_experiment,
                            ExperimentCase const& p_case,
                            AssetResolver const& p_assets)
{
    ScenarioSource source;
    ROBOTIK_TRY_ASSIGN(source, loadScenarioSource(p_case.scenario));
    source.inputs = p_case.inputs;
    if (!p_experiment.world.empty())
    {
        ROBOTIK_TRY_ASSIGN(source.world, ConfigNode::load(p_experiment.world));
        source.world_file = p_experiment.world;
    }
    for (auto const& [path, value] : p_case.overrides)
    {
        if (Result<void> const changed = overrideValue(source, path, value);
            !changed)
        {
            return failure(p_experiment.file.string() + ", case '" + p_case.id +
                           "': " + changed.error());
        }
    }
    Scenario scenario;
    ROBOTIK_TRY_ASSIGN(scenario, readScenario(source, p_assets));
    if (!p_case.behavior_tree.empty())
    {
        scenario.mission.controller.behavior_tree = p_case.behavior_tree;
    }
    scenario.mission.faults.insert(scenario.mission.faults.end(),
                                   p_case.faults.begin(),
                                   p_case.faults.end());
    // The injector expects its plan in time order.
    std::ranges::stable_sort(scenario.mission.faults,
                             [](Fault const& p_a, Fault const& p_b)
                             { return p_a.at < p_b.at; });
    scenario.mission.random_faults.insert(scenario.mission.random_faults.end(),
                                          p_case.random_faults.begin(),
                                          p_case.random_faults.end());
    scenario.assertions.insert(scenario.assertions.end(),
                               p_experiment.assertions.begin(),
                               p_experiment.assertions.end());
    return scenario;
}

// -----------------------------------------------------------------------------
std::vector<ExperimentRun> planRuns(Experiment const& p_experiment,
                                    std::optional<std::uint64_t> p_seed)
{
    std::vector<ExperimentRun> runs = p_experiment.regression_runs;
    std::vector<std::optional<std::uint64_t>> seeds;
    if (p_seed)
    {
        seeds.emplace_back(*p_seed);
    }
    else
    {
        seeds.assign(p_experiment.seeds.begin(), p_experiment.seeds.end());
    }
    if (seeds.empty())
    {
        seeds.emplace_back(std::nullopt);
    }
    for (ExperimentCase const& item : p_experiment.cases)
    {
        for (std::optional<std::uint64_t> const seed : seeds)
        {
            runs.push_back(ExperimentRun{ item.id, {}, seed });
        }
    }
    return runs;
}

// -----------------------------------------------------------------------------
Result<ExperimentCase> caseOf(Experiment const& p_experiment,
                              ExperimentRun const& p_run)
{
    for (ExperimentCase const& item : p_experiment.cases)
    {
        if (item.id == p_run.case_id)
        {
            ExperimentCase result = item;
            for (auto const& [name, value] : p_run.inputs)
            {
                result.inputs[name] = value;
            }
            return result;
        }
    }
    return failure(p_experiment.file.string() + ": no case '" + p_run.case_id +
                   "'");
}

// -----------------------------------------------------------------------------
Result<std::vector<ExperimentRun>>
readFailedRuns(Experiment const& p_experiment,
               std::filesystem::path const& p_report)
{
    // A JSON file is a YAML file: the reader of the scenarios reads it.
    ConfigNode report;
    ROBOTIK_TRY_ASSIGN(report, ConfigNode::load(p_report));
    std::string const where = p_report.string();
    if (report.text("experiment") != p_experiment.id)
    {
        return failure(where + ": the report of '" + report.text("experiment") +
                       "', not of the experiment '" + p_experiment.id + "'");
    }
    ConfigNode failed;
    for (ConfigNode const& run : report.at("runs").items())
    {
        if (run.text("passed") == "true")
        {
            continue;
        }
        ConfigNode entry;
        entry.put("case", ConfigNode(run.text("case")));
        entry.put("seed", run.at("seed"));
        entry.put("inputs", run.at("inputs"));
        failed.push(std::move(entry));
    }
    return readRuns(p_experiment, failed, where);
}

// -----------------------------------------------------------------------------
/// A text between double quotes, for a YAML flow map.
static std::string quotedText(std::string const& p_text)
{
    std::string text = "\"";
    for (char const c : p_text)
    {
        if (c == '"' || c == '\\')
        {
            text += '\\';
        }
        text += c;
    }
    return text + "\"";
}

// -----------------------------------------------------------------------------
/// True when two runs are the same case, values and seed.
static bool sameRun(ExperimentRun const& p_a, ExperimentRun const& p_b)
{
    return p_a.case_id == p_b.case_id && p_a.seed == p_b.seed &&
           p_a.inputs == p_b.inputs;
}

// -----------------------------------------------------------------------------
Result<std::size_t> keepFailures(Experiment const& p_experiment,
                                 RunReport const& p_report)
{
    if (p_experiment.regressions.empty())
    {
        return failure(p_experiment.file.string() +
                       ": keep the failures where? Give the experiment a "
                       "regressions: x.regressions.yaml file");
    }
    std::vector<ExperimentRun> runs = p_experiment.regression_runs;
    std::size_t added = 0U;
    for (RunRecord const& record : p_report.runs)
    {
        if (record.passed)
        {
            continue;
        }
        ExperimentRun run{ record.case_id,
                           { record.inputs.begin(), record.inputs.end() },
                           record.seed };
        if (std::ranges::none_of(runs,
                                 [&](ExperimentRun const& p_known)
                                 { return sameRun(p_known, run); }))
        {
            runs.push_back(std::move(run));
            ++added;
        }
    }
    std::ofstream file(p_experiment.regressions);
    file << "# Runs that failed once. robotik-run plays them before the other "
            "runs of\n# the experiment; --keep-failures adds the new "
            "failures.\nregressions:\n";
    for (ExperimentRun const& run : runs)
    {
        file << "  - { case: " << quotedText(run.case_id);
        if (run.seed)
        {
            file << ", seed: " << *run.seed;
        }
        file << ", inputs: {";
        bool first = true;
        for (auto const& [name, value] : run.inputs)
        {
            file << (first ? " " : ", ") << quotedText(name) << ": "
                 << quotedText(value);
            first = false;
        }
        file << (first ? "} }\n" : " } }\n");
    }
    if (!file)
    {
        return failure(p_experiment.regressions.string() +
                       ": cannot be written");
    }
    return added;
}

} // namespace robotik
