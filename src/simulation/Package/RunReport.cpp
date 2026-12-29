// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/RunReport.hpp"

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <ostream>
#include <set>
#include <sstream>

namespace robotik
{

// -----------------------------------------------------------------------------
//! One line for the joints of estimated limits, grouped by robot:
//! "robot: joint1, joint2; left: joint1".
static std::string estimatedSummary(std::vector<std::string> const& p_joints)
{
    std::string text;
    std::string robot;
    for (std::string const& full : p_joints)
    {
        std::size_t const dot = full.find('.');
        std::string const owner = full.substr(0, dot);
        std::string const joint = full.substr(dot + 1);
        if (owner != robot)
        {
            text += (text.empty() ? "" : "; ") + owner + ": " + joint;
            robot = owner;
        }
        else
        {
            text += ", " + joint;
        }
    }
    return text;
}

// -----------------------------------------------------------------------------
RunRecord captureRun(Simulation const& p_simulation,
                     std::string p_case,
                     std::vector<std::string> const& p_metrics)
{
    // Which run: enough to play it again.
    RunRecord record;
    record.case_id = std::move(p_case);
    record.scenario = p_simulation.scenario().mission.id;
    record.seed = p_simulation.seed().value;
    for (auto const& [name, value] : p_simulation.scenario().mission.inputs)
    {
        record.inputs.emplace_back(name, value.text);
    }

    // How it ended.
    record.outcome = toString(p_simulation.outcome());
    record.time = p_simulation.time();
    record.passed = p_simulation.passed();

    // What was simulated, and what was given: a pass with true positions
    // proves less than a pass with a camera.
    record.perception_mock = robotik::hasPerceptionMock(p_simulation.mission());
    record.perception = robotik::perceptionSummary(p_simulation.mission());
    record.localization =
        toString(p_simulation.scenario().mission.localization);
    record.hearing = toString(p_simulation.scenario().mission.hearing);
    PhysicsSpec const& physics = p_simulation.scenario().cell.physics;
    record.physics = toString(physics.fidelity);
    if (hasMobileBase(p_simulation.scenario().cell) &&
        physics.backend == PhysicsSpec::Backend::Mujoco)
    {
        record.locomotion = toString(locomotionOf(physics));
    }
    for (auto const& [id, level] : physics.overrides)
    {
        record.physics += ", " + id + ": " + toString(level);
    }

    // The limits that no file gives, so that RobotIK chose.
    for (RobotRuntime const* runtime : p_simulation.cell().runtimes())
    {
        JointSet const& joints = runtime->robot().getJoints();
        for (JointId const id : limitsOf(joints).estimated)
        {
            record.estimated_limits.push_back(runtime->robot().getId() + "." +
                                              joints.getName(id));
        }
    }
    record.checks = p_simulation.checks();

    // What the robot decided: its plans, then the goals it tried.
    Diagnostics const now = p_simulation.mission().getDiagnostics();
    if (PlanExecutor const* planner = now.planner)
    {
        PlannerSummary& summary = record.planner;
        summary.used = true;
        summary.state = toString(planner->state());
        summary.replans = planner->replans();
        summary.failure = planner->failure();
        for (PlanningRecord const& plan : planner->history())
        {
            PlanSummary entry;
            entry.time = plan.time;
            entry.cause = plan.cause;
            entry.result = toString(plan.result.status);
            for (GroundAction const& step : plan.result.steps)
            {
                entry.steps.push_back(toString(Atom{ step.name, step.args }));
            }
            entry.expanded = plan.result.expanded;
            entry.elapsed = plan.result.elapsed;
            summary.plans.push_back(std::move(entry));
        }
    }
    for (Attempt const& attempt : now.attempts)
    {
        record.goals.push_back(toString(attempt));
    }
    if (Story const* story = p_simulation.mission().story())
    {
        record.story = story->log();
    }

    // The measures asked by the experiment; one that does not exist stays
    // empty.
    for (std::string const& name : p_metrics)
    {
        Evaluation const measured = p_simulation.evaluate(name);
        record.metrics.emplace_back(name,
                                    measured.known
                                        ? std::optional<double>(measured.value)
                                        : std::nullopt);
    }
    return record;
}

// -----------------------------------------------------------------------------
bool passed(RunReport const& p_report)
{
    return !p_report.runs.empty() &&
           std::ranges::all_of(p_report.runs,
                               [](RunRecord const& p_run) noexcept
                               { return p_run.passed; });
}

// -----------------------------------------------------------------------------
//! Writes which values of each input the runs played, with the failed runs
//! of each value, and the assertions that did not apply: where the failures
//! gather, and what the runs did not test.
static void writeCoverage(RunReport const& p_report, std::ostream& p_out)
{
    // The values that each input took, and how the runs ended.
    struct Played
    {
        std::string value;
        std::size_t runs = 0U;
        std::size_t failed = 0U;
    };
    std::vector<std::pair<std::string, std::vector<Played>>> inputs;
    // An assertion is its place in the list of its scenario: two
    // assertions may have the same text.
    struct Ignored
    {
        std::string scenario;
        std::size_t index = 0U;
        std::string text;
        std::size_t runs = 0U;
        std::size_t not_applicable = 0U;
    };
    std::vector<Ignored> ignored;
    std::set<std::string> scenarios;

    // Count over all the runs.
    for (RunRecord const& run : p_report.runs)
    {
        for (auto const& [name, value] : run.inputs)
        {
            auto input = std::ranges::find(
                inputs,
                name,
                &std::pair<std::string, std::vector<Played>>::first);
            if (input == inputs.end())
            {
                inputs.emplace_back(name, std::vector<Played>{});
                input = std::prev(inputs.end());
            }
            auto played =
                std::ranges::find(input->second, value, &Played::value);
            if (played == input->second.end())
            {
                input->second.push_back(Played{ value });
                played = std::prev(input->second.end());
            }
            ++played->runs;
            played->failed += run.passed ? 0U : 1U;
        }
        scenarios.insert(run.scenario);
        for (std::size_t i = 0; i < run.checks.size(); ++i)
        {
            auto found = std::ranges::find_if(
                ignored,
                [&](Ignored const& p_ignored) noexcept
                {
                    return p_ignored.scenario == run.scenario &&
                           p_ignored.index == i;
                });
            if (found == ignored.end())
            {
                ignored.push_back({ run.scenario, i, run.checks[i].text });
                found = std::prev(ignored.end());
            }
            ++found->runs;
            found->not_applicable +=
                run.checks[i].verdict == Check::Verdict::NotApplicable ? 1U
                                                                       : 0U;
        }
    }

    // Write the inputs that varied.
    bool title = false;
    for (auto const& [name, played] : inputs)
    {
        if (played.size() < 2U)
        {
            continue; // the same value in every run: nothing to compare
        }
        if (!title)
        {
            p_out << "coverage: value (runs, failed)\n";
            title = true;
        }
        p_out << "  " << name << ':';
        for (Played const& value : played)
        {
            p_out << "  " << value.value << " (" << value.runs << ", "
                  << value.failed << ')';
        }
        p_out << '\n';
    }

    // Write the assertions that some runs could not judge.
    for (Ignored const& assertion : ignored)
    {
        if (assertion.not_applicable == 0U)
        {
            continue;
        }
        p_out << "not applicable in " << assertion.not_applicable << '/'
              << assertion.runs << " runs"
              << (scenarios.size() > 1U ? " of " + assertion.scenario : "")
              << ": " << assertion.text << '\n';
    }
}

// -----------------------------------------------------------------------------
void writeText(RunReport const& p_report, std::ostream& p_out)
{
    std::size_t passed_runs = 0;
    for (RunRecord const& run : p_report.runs)
    {
        passed_runs += run.passed ? 1U : 0U;

        // The verdict, and what makes the run again: its case, seed, inputs.
        p_out << (run.passed ? "[PASS] " : "[FAIL] ") << std::left
              << std::setw(24) << run.case_id << " seed=" << std::setw(6)
              << run.seed;
        for (auto const& [name, value] : run.inputs)
        {
            p_out << ' ' << name << '=' << value;
        }

        // The run never started: there is nothing more to say.
        if (!run.error.empty())
        {
            p_out << " error: " << run.error << '\n';
            continue;
        }

        // The end of the run, with what differs from the usual settings.
        p_out << " " << run.outcome << " at " << run.time.value() << " s"
              << (run.perception_mock ? " (perception " + run.perception + ")"
                                      : "")
              << (run.physics.empty() || run.physics == "abstract"
                      ? ""
                      : " (physics " + run.physics + ")")
              << (run.localization.empty() || run.localization == "truth"
                      ? ""
                      : " (localization " + run.localization + ")")
              << (run.locomotion.empty() || run.locomotion == "kinematic"
                      ? ""
                      : " (locomotion " + run.locomotion + ")");
        for (auto const& [name, value] : run.metrics)
        {
            p_out << "  " << name << '=';
            if (value)
            {
                p_out << *value;
            }
            else
            {
                p_out << '?';
            }
        }
        p_out << '\n';

        // Below, indented: what explains the line.
        if (!run.estimated_limits.empty())
        {
            p_out << "         estimated acceleration and jerk: "
                  << estimatedSummary(run.estimated_limits) << '\n';
        }
        if (run.planner.used)
        {
            p_out << "         planner " << run.planner.state << ": "
                  << run.planner.plans.size() << " plan(s), "
                  << run.planner.replans << " replan(s)";
            if (!run.planner.failure.empty())
            {
                p_out << "  (" << run.planner.failure << ')';
            }
            p_out << '\n';
        }

        // Only the assertions that a person must look at.
        for (Check const& check : run.checks)
        {
            if (check.verdict != Check::Verdict::Passed)
            {
                p_out << "         " << toString(check.verdict) << ' '
                      << check.text << "  (" << check.detail << ", expected "
                      << check.expected << ", at " << check.time.value()
                      << " s)\n";
            }
        }
    }

    // The summary of all the runs.
    writeCoverage(p_report, p_out);
    p_out << p_report.experiment << ": " << passed_runs << '/'
          << p_report.runs.size() << " runs passed\n";
}

// -----------------------------------------------------------------------------
//! A list in JSON. With an indent, one item per line; without, on one line.
template <typename Items, typename Text>
static std::string
listOf(Items const& p_items, std::string const& p_indent, Text p_text)
{
    if (p_items.empty())
    {
        return "[]";
    }
    if (p_indent.empty())
    {
        return "[" + joined(p_items, ", ", p_text) + "]";
    }
    std::string const line = "\n" + p_indent + "  ";
    return "[" + line + joined(p_items, "," + line, p_text) + "\n" + p_indent +
           "]";
}

// -----------------------------------------------------------------------------
//! A map of names in JSON, on one line.
template <typename Entries, typename Text>
static std::string mapOf(Entries const& p_entries, Text p_text)
{
    return "{" +
           joined(p_entries,
                  ", ",
                  [&](auto const& p_entry)
                  {
                      return jsonText(p_entry.first) + ": " +
                             p_text(p_entry.second);
                  }) +
           "}";
}

// -----------------------------------------------------------------------------
static std::string toJson(bool p_value)
{
    return p_value ? "true" : "false";
}

// -----------------------------------------------------------------------------
static std::string toJson(PlanSummary const& p_plan)
{
    return "{ \"time\": " + jsonNumber(p_plan.time.value()) +
           ", \"cause\": " + jsonText(p_plan.cause) +
           ", \"result\": " + jsonText(p_plan.result) +
           ", \"expanded\": " + std::to_string(p_plan.expanded) +
           ", \"milliseconds\": " +
           jsonNumber(p_plan.elapsed.value() * 1000.0) +
           ", \"steps\": " + listOf(p_plan.steps, "", jsonText) + " }";
}

// -----------------------------------------------------------------------------
static std::string toJson(Check const& p_check)
{
    return "{ \"name\": " + jsonText(p_check.text) +
           ", \"phase\": " + jsonText(toString(p_check.phase)) +
           ", \"verdict\": " + jsonText(toString(p_check.verdict)) +
           ", \"value\": " + jsonNumber(p_check.value) +
           ", \"expected\": " + jsonText(p_check.expected) +
           ", \"time\": " + jsonNumber(p_check.time.value()) +
           ", \"detail\": " + jsonText(p_check.detail) + " }";
}

// -----------------------------------------------------------------------------
static std::string toJson(RunRecord const& p_run)
{
    std::string text = "{\n";
    auto const add = [&text](char const* p_name, std::string const& p_value)
    { text += "      " + jsonText(p_name) + ": " + p_value + ",\n"; };
    add("case", jsonText(p_run.case_id));
    add("scenario", jsonText(p_run.scenario));
    add("seed", std::to_string(p_run.seed));
    add("inputs", mapOf(p_run.inputs, jsonText));
    add("outcome", jsonText(p_run.outcome));
    add("time", jsonNumber(p_run.time.value()));
    add("passed", toJson(p_run.passed));
    add("perception", jsonText(p_run.perception));
    add("physics", jsonText(p_run.physics));
    add("localization", jsonText(p_run.localization));
    add("locomotion", jsonText(p_run.locomotion));
    add("hearing", jsonText(p_run.hearing));
    add("estimated_limits", listOf(p_run.estimated_limits, "", jsonText));
    // What a run may not have is left out.
    if (!p_run.error.empty())
    {
        add("error", jsonText(p_run.error));
    }
    if (PlannerSummary const& planner = p_run.planner; planner.used)
    {
        add("planner",
            "{\n        \"state\": " + jsonText(planner.state) +
                ",\n        \"replans\": " + std::to_string(planner.replans) +
                ",\n        \"failure\": " + jsonText(planner.failure) +
                ",\n        \"plans\": " +
                listOf(planner.plans,
                       "        ",
                       [](PlanSummary const& p_plan)
                       { return toJson(p_plan); }) +
                "\n      }");
    }
    if (!p_run.goals.empty())
    {
        add("goals", listOf(p_run.goals, "      ", jsonText));
    }
    if (!p_run.story.empty())
    {
        add("story", listOf(p_run.story, "      ", jsonText));
    }
    add("metrics",
        mapOf(p_run.metrics,
              [](std::optional<double> const& p_value)
              { return p_value ? jsonNumber(*p_value) : "null"; }));
    return text + "      \"assertions\": " +
           listOf(p_run.checks,
                  "      ",
                  [](Check const& p_check) { return toJson(p_check); }) +
           "\n    }";
}

// -----------------------------------------------------------------------------
void writeJson(RunReport const& p_report, std::ostream& p_out)
{
    p_out << "{\n  \"experiment\": " << jsonText(p_report.experiment)
          << ",\n  \"passed\": " << toJson(passed(p_report))
          << ",\n  \"runs\": "
          << listOf(p_report.runs,
                    "  ",
                    [](RunRecord const& p_run) { return toJson(p_run); })
          << "\n}\n";
}

} // namespace robotik
