// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Experiment.hpp"

#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Reads the inject_fault steps that prepare one experiment case.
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
//! Reads a map of input values: @c { name: value }.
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
//! True when @p_experiment has a case @p_id.
static bool hasCase(Experiment const& p_experiment, std::string_view p_id)
{
    return std::ranges::any_of(
        p_experiment.cases,
        [&](ExperimentCase const& p_case) noexcept
        { return p_case.id == p_id || p_case.family == p_id; });
}

// -----------------------------------------------------------------------------
//! The family of a generated case id (@c check_in for
//! @c check_in[arrival=600]); the id itself for another case. A run kept
//! by its family and all its inputs is played again even when the
//! generation of the experiment changed.
static std::string familyOf(std::string const& p_id)
{
    return p_id.substr(0U, p_id.find('['));
}

// -----------------------------------------------------------------------------
//! The id of a generated case: its family and the values given to it,
//! names sorted.
static std::string
generatedId(std::string const& p_family,
            std::map<std::string, std::string, std::less<>> const& p_values)
{
    std::string id = p_family + "[";
    bool first = true;
    for (auto const& [name, value] : p_values)
    {
        id += (first ? "" : ",") + name + "=" + value;
        first = false;
    }
    return id + "]";
}

// -----------------------------------------------------------------------------
//! A number as a file writes it: @c 0.1, @c 1200.
static std::string formatNumber(double p_value)
{
    std::ostringstream text;
    text << p_value;
    return text.str();
}

//! Most combinations @c all and @c pairwise look at.
static constexpr std::size_t MOST_COMBINATIONS = 20000U;

//! One value per generated input, in the order of the inputs.
using Row = std::vector<std::string>;

// -----------------------------------------------------------------------------
//! The values @c all and @c pairwise give to an input.
static Result<std::vector<std::string>> valuesOf(ScenarioInput const& p_input,
                                                 std::size_t p_samples,
                                                 bool p_edges,
                                                 Seed p_seed)
{
    std::vector<std::string> values;
    auto add = [&values](std::string p_value)
    {
        if (std::ranges::find(values, p_value) == values.end())
        {
            values.push_back(std::move(p_value));
        }
    };
    using Kind = ScenarioInput::Kind;
    if (p_input.kind == Kind::OneOf)
    {
        for (std::string const& choice : p_input.choices)
        {
            add(choice);
        }
        return values;
    }
    if (p_input.kind == Kind::Range && p_input.step > 0.0)
    {
        for (std::size_t k = 0U;; ++k)
        {
            double const value =
                p_input.min + static_cast<double>(k) * p_input.step;
            if (value > p_input.max + 1e-9 * p_input.step)
            {
                break;
            }
            add(formatNumber(value));
        }
        return values;
    }
    if (p_samples == 0U)
    {
        return failure("input '" + p_input.name +
                       "' takes any number: give generate.samples");
    }
    Random random(p_seed.derive(p_input.name));
    for (std::size_t k = 0U; k < p_samples; ++k)
    {
        if (p_input.kind == Kind::Range)
        {
            // Evenly spaced, the bounds included.
            double const part = p_samples == 1U
                                    ? 0.5
                                    : static_cast<double>(k) /
                                          static_cast<double>(p_samples - 1U);
            add(formatNumber(p_input.min + part * (p_input.max - p_input.min)));
        }
        else if (p_input.kind == Kind::Uniform)
        {
            add(formatNumber(random.uniform(p_input.min, p_input.max)));
        }
        else
        {
            add(formatNumber(random.normal(p_input.mean, p_input.sigma)));
        }
    }
    if (p_edges && p_input.kind == Kind::Uniform)
    {
        add(formatNumber(p_input.min));
        add(formatNumber(p_input.max));
    }
    if (p_edges && p_input.kind == Kind::Normal)
    {
        add(formatNumber(p_input.mean - 2.0 * p_input.sigma));
        add(formatNumber(p_input.mean + 2.0 * p_input.sigma));
    }
    return values;
}

// -----------------------------------------------------------------------------
//! One value drawn for an input, for @c random.
static std::string drawOf(ScenarioInput const& p_input, Random& p_random)
{
    using Kind = ScenarioInput::Kind;
    if (p_input.kind == Kind::OneOf)
    {
        return p_input.choices[static_cast<std::size_t>(
            p_random.next() % p_input.choices.size())];
    }
    if (p_input.kind == Kind::Range && p_input.step > 0.0)
    {
        auto const steps = static_cast<std::uint64_t>(
            std::floor((p_input.max - p_input.min) / p_input.step + 1e-9));
        return formatNumber(
            p_input.min +
            static_cast<double>(p_random.next() % (steps + 1U)) * p_input.step);
    }
    if (p_input.kind == Kind::Normal)
    {
        return formatNumber(p_random.normal(p_input.mean, p_input.sigma));
    }
    return formatNumber(p_random.uniform(p_input.min, p_input.max));
}

// -----------------------------------------------------------------------------
//! The pairwise choice: rows of @p_rows, taken one at a time, each the row
//! that covers the most pairs of values not covered yet (the first one on
//! a tie), until every pair that a row has is covered. A single value
//! counts as an item too, so that one input alone gets each value once.
static std::vector<Row> pairwise(std::vector<Row> const& p_rows)
{
    using Item = std::pair<std::pair<std::size_t, std::string>,
                           std::pair<std::size_t, std::string>>;
    auto itemsOf = [](Row const& p_row)
    {
        std::vector<Item> items;
        for (std::size_t i = 0U; i < p_row.size(); ++i)
        {
            items.push_back({ { i, p_row[i] }, { i, p_row[i] } });
            for (std::size_t j = i + 1U; j < p_row.size(); ++j)
            {
                items.push_back({ { i, p_row[i] }, { j, p_row[j] } });
            }
        }
        return items;
    };
    std::set<Item> covered;
    std::vector<Row> chosen;
    std::vector<bool> taken(p_rows.size(), false);
    for (;;)
    {
        std::size_t best = p_rows.size();
        std::size_t best_gain = 0U;
        for (std::size_t r = 0U; r < p_rows.size(); ++r)
        {
            if (taken[r])
            {
                continue;
            }
            std::size_t gain = 0U;
            for (Item const& item : itemsOf(p_rows[r]))
            {
                gain += covered.contains(item) ? 0U : 1U;
            }
            if (gain > best_gain)
            {
                best = r;
                best_gain = gain;
            }
        }
        if (best == p_rows.size())
        {
            return chosen;
        }
        taken[best] = true;
        for (Item const& item : itemsOf(p_rows[best]))
        {
            covered.insert(item);
        }
        chosen.push_back(p_rows[best]);
    }
}

// -----------------------------------------------------------------------------
//! The cases that @c generate: makes of @p_base: one per chosen
//! combination of the values of the inputs that the case does not fix.
static Result<std::vector<ExperimentCase>>
generateCases(ExperimentCase const& p_base,
              ConfigNode const& p_node,
              Experiment::Generation& p_summary)
{
    ROBOTIK_TRY(p_node.checkKeys(
        { "strategy", "samples", "count", "edges", "seed" }, "generate"));
    std::string const strategy =
        p_node.text("strategy").empty() ? "all" : p_node.text("strategy");
    if (strategy != "all" && strategy != "pairwise" && strategy != "random")
    {
        return failure("generate.strategy must be all, pairwise or random");
    }
    std::uint32_t samples = 0U;
    ROBOTIK_TRY_ASSIGN(samples, p_node.count("samples", 0U));
    std::uint32_t count = 0U;
    ROBOTIK_TRY_ASSIGN(count, p_node.count("count", 0U));
    bool edges = false;
    ROBOTIK_TRY_ASSIGN(edges, p_node.flag("edges", false));
    std::uint32_t seed = 0U;
    ROBOTIK_TRY_ASSIGN(seed, p_node.count("seed", 0U));
    if (strategy == "random" && count == 0U)
    {
        return failure("generate: strategy random needs a count");
    }

    ConfigNode document;
    ROBOTIK_TRY_ASSIGN(document, ConfigNode::load(p_base.scenario));
    ConfigNode const& section = document.at("scenario");
    std::vector<ScenarioInput> declared;
    ROBOTIK_TRY_ASSIGN(declared, readInputDeclarations(section));
    std::vector<std::string> constraints;
    for (ConfigNode const& item : section.at("constraints").items())
    {
        constraints.push_back(item.isScalar() ? item.scalar() : std::string());
    }
    std::vector<ScenarioInput> free;
    for (ScenarioInput const& input : declared)
    {
        if (!p_base.inputs.contains(input.name))
        {
            free.push_back(input);
        }
    }
    if (free.empty())
    {
        return failure("generate: the scenario has no input left to vary");
    }

    // The values of a row with those of the case, checked by the scenario.
    auto valuesOfRow = [&](Row const& p_row)
    {
        std::map<std::string, std::string, std::less<>> values = p_base.inputs;
        for (std::size_t i = 0U; i < free.size(); ++i)
        {
            values[free[i].name] = p_row[i];
        }
        return values;
    };
    auto accepted = [&](Row const& p_row) -> Result<bool>
    {
        InputValues chosen;
        ROBOTIK_TRY_ASSIGN(chosen, chooseInputs(declared, valuesOfRow(p_row)));
        std::size_t broken = 0U;
        ROBOTIK_TRY_ASSIGN(broken, brokenConstraint(constraints, chosen));
        return broken == constraints.size();
    };

    std::vector<Row> rows;
    Seed const draws = Seed{ seed }.derive("generate").derive(p_base.id);
    if (strategy == "random")
    {
        Random random(draws);
        std::size_t tries = 0U;
        while (rows.size() < count && tries < 100U * count)
        {
            ++tries;
            Row row;
            for (ScenarioInput const& input : free)
            {
                row.push_back(drawOf(input, random));
            }
            bool ok = false;
            ROBOTIK_TRY_ASSIGN(ok, accepted(row));
            p_summary.refused += ok ? 0U : 1U;
            if (ok && std::ranges::find(rows, row) == rows.end())
            {
                rows.push_back(std::move(row));
            }
        }
        p_summary.combinations = tries;
    }
    else
    {
        std::vector<std::vector<std::string>> axes;
        std::size_t product = 1U;
        for (ScenarioInput const& input : free)
        {
            std::vector<std::string> values;
            ROBOTIK_TRY_ASSIGN(values, valuesOf(input, samples, edges, draws));
            product *= values.size();
            if (product > MOST_COMBINATIONS)
            {
                return failure("generate: more than " +
                               std::to_string(MOST_COMBINATIONS) +
                               " combinations; give fewer values, a step, or "
                               "strategy random");
            }
            axes.push_back(std::move(values));
        }
        p_summary.combinations = product;
        // Every combination, the last input changing first.
        std::vector<std::size_t> at(axes.size(), 0U);
        for (std::size_t n = 0U; n < product; ++n)
        {
            Row row;
            for (std::size_t i = 0U; i < axes.size(); ++i)
            {
                row.push_back(axes[i][at[i]]);
            }
            for (std::size_t i = axes.size(); i-- > 0U;)
            {
                if (++at[i] < axes[i].size())
                {
                    break;
                }
                at[i] = 0U;
            }
            bool ok = false;
            ROBOTIK_TRY_ASSIGN(ok, accepted(row));
            p_summary.refused += ok ? 0U : 1U;
            if (ok)
            {
                rows.push_back(std::move(row));
            }
        }
        if (strategy == "pairwise")
        {
            rows = pairwise(rows);
        }
    }

    std::vector<ExperimentCase> cases;
    for (Row const& row : rows)
    {
        ExperimentCase item = p_base;
        item.family = p_base.id;
        std::map<std::string, std::string, std::less<>> varied;
        for (std::size_t i = 0U; i < free.size(); ++i)
        {
            varied[free[i].name] = row[i];
        }
        item.id = generatedId(p_base.id, varied);
        item.inputs = valuesOfRow(row);
        cases.push_back(std::move(item));
    }
    p_summary.case_id = p_base.id;
    p_summary.strategy = strategy;
    p_summary.cases = cases.size();
    return cases;
}

// -----------------------------------------------------------------------------
//! Reads a list of runs: @c { case, seed, inputs } each.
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
//! Reads one case of the experiment.
static Result<ExperimentCase> readCase(Experiment const& p_experiment,
                                       std::filesystem::path const& p_root,
                                       ConfigNode const& p_item)
{
    ExperimentCase run;
    ROBOTIK_TRY(p_item.checkKeys({ "id",
                                   "scenario",
                                   "controller",
                                   "overrides",
                                   "setup",
                                   "inputs",
                                   "generate" },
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
//! Reads the experiment section; errors are prefixed by the caller.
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
        if (!item.has("generate"))
        {
            experiment.cases.push_back(std::move(run));
            continue;
        }
        Experiment::Generation summary;
        Result<std::vector<ExperimentCase>> made =
            generateCases(run, item.at("generate"), summary);
        if (!made)
        {
            return failure("case '" + run.id + "': " + made.error());
        }
        for (ExperimentCase& generated : made.value())
        {
            experiment.cases.push_back(std::move(generated));
        }
        experiment.generations.push_back(std::move(summary));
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
                            AssetResolver const& p_assets,
                            std::string_view p_llm)
{
    ScenarioSource source;
    ROBOTIK_TRY_ASSIGN(source, loadScenarioSource(p_case.scenario));
    source.inputs = p_case.inputs;
    source.llm = std::string(p_llm);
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
                             [](Fault const& p_a, Fault const& p_b) noexcept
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
    // A run kept by the family of a generated case: any case of the family,
    // with the values of the run.
    for (ExperimentCase const& item : p_experiment.cases)
    {
        if (!item.family.empty() && item.family == p_run.case_id)
        {
            ExperimentCase result = item;
            result.inputs = p_run.inputs;
            result.id = generatedId(item.family, p_run.inputs);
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
        entry.put("case", ConfigNode(familyOf(run.text("case"))));
        entry.put("seed", run.at("seed"));
        entry.put("inputs", run.at("inputs"));
        failed.push(std::move(entry));
    }
    return readRuns(p_experiment, failed, where);
}

// -----------------------------------------------------------------------------
//! A text between double quotes, for a YAML flow map.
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
//! True when two runs are the same case, values and seed.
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
        ExperimentRun run{ familyOf(record.case_id),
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
