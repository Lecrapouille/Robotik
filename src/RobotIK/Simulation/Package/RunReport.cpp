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
//! Escapes a string as a JSON string.
static std::string quoted(std::string_view p_text)
{
    std::string result = "\"";
    for (char const character : p_text)
    {
        switch (character)
        {
            case '"':
                result += "\\\"";
                break;
            case '\\':
                result += "\\\\";
                break;
            case '\n':
                result += "\\n";
                break;
            case '\t':
                result += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(character) < 0x20U)
                {
                    std::ostringstream code;
                    code << "\\u" << std::hex << std::setw(4)
                         << std::setfill('0') << static_cast<int>(character);
                    result += code.str();
                }
                else
                {
                    result += character;
                }
        }
    }
    return result + "\"";
}

// -----------------------------------------------------------------------------
//! Prints a finite number, or null when it is not.
static std::string number(double p_value)
{
    if (!std::isfinite(p_value))
    {
        return "null";
    }
    std::ostringstream stream;
    stream << std::setprecision(10) << p_value;
    return stream.str();
}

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
    RunRecord record;
    record.case_id = std::move(p_case);
    record.scenario = p_simulation.scenario().mission.id;
    record.seed = p_simulation.seed().value;
    for (auto const& [name, value] : p_simulation.scenario().mission.inputs)
    {
        record.inputs.emplace_back(name, value.text);
    }
    record.outcome = toString(p_simulation.outcome());
    record.time = p_simulation.time();
    record.passed = p_simulation.passed();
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
            auto found = std::ranges::find_if(ignored,
                                              [&](Ignored const& p_ignored) noexcept
                                              {
                                                  return p_ignored.scenario ==
                                                             run.scenario &&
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
        p_out << (run.passed ? "[PASS] " : "[FAIL] ") << std::left
              << std::setw(24) << run.case_id << " seed=" << std::setw(6)
              << run.seed;
        for (auto const& [name, value] : run.inputs)
        {
            p_out << ' ' << name << '=' << value;
        }
        if (!run.error.empty())
        {
            p_out << " error: " << run.error << '\n';
            continue;
        }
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
    writeCoverage(p_report, p_out);
    p_out << p_report.experiment << ": " << passed_runs << '/'
          << p_report.runs.size() << " runs passed\n";
}

// -----------------------------------------------------------------------------
void writeJson(RunReport const& p_report, std::ostream& p_out)
{
    p_out << "{\n  \"experiment\": " << quoted(p_report.experiment)
          << ",\n  \"passed\": " << (passed(p_report) ? "true" : "false")
          << ",\n  \"runs\": [";
    for (std::size_t i = 0; i < p_report.runs.size(); ++i)
    {
        RunRecord const& run = p_report.runs[i];
        p_out << (i == 0U ? "\n" : ",\n") << "    {\n"
              << "      \"case\": " << quoted(run.case_id) << ",\n"
              << "      \"scenario\": " << quoted(run.scenario) << ",\n"
              << "      \"seed\": " << run.seed << ",\n"
              << "      \"inputs\": {";
        for (std::size_t k = 0; k < run.inputs.size(); ++k)
        {
            p_out << (k == 0U ? "" : ", ") << quoted(run.inputs[k].first)
                  << ": " << quoted(run.inputs[k].second);
        }
        p_out << "},\n"
              << "      \"outcome\": " << quoted(run.outcome) << ",\n"
              << "      \"time\": " << number(run.time.value()) << ",\n"
              << "      \"passed\": " << (run.passed ? "true" : "false")
              << ",\n"
              << "      \"perception\": " << quoted(run.perception) << ",\n"
              << "      \"physics\": " << quoted(run.physics) << ",\n"
              << "      \"localization\": " << quoted(run.localization) << ",\n"
              << "      \"locomotion\": " << quoted(run.locomotion) << ",\n"
              << "      \"hearing\": " << quoted(run.hearing) << ",\n"
              << "      \"estimated_limits\": [";
        for (std::size_t k = 0; k < run.estimated_limits.size(); ++k)
        {
            p_out << (k == 0 ? "" : ", ") << quoted(run.estimated_limits[k]);
        }
        p_out << "],\n";
        if (!run.error.empty())
        {
            p_out << "      \"error\": " << quoted(run.error) << ",\n";
        }
        if (run.planner.used)
        {
            PlannerSummary const& planner = run.planner;
            p_out << "      \"planner\": {\n"
                  << "        \"state\": " << quoted(planner.state) << ",\n"
                  << "        \"replans\": " << planner.replans << ",\n"
                  << "        \"failure\": " << quoted(planner.failure) << ",\n"
                  << "        \"plans\": [";
            for (std::size_t p = 0; p < planner.plans.size(); ++p)
            {
                PlanSummary const& plan = planner.plans[p];
                p_out << (p == 0U ? "\n" : ",\n")
                      << "          { \"time\": " << number(plan.time.value())
                      << ", \"cause\": " << quoted(plan.cause)
                      << ", \"result\": " << quoted(plan.result)
                      << ", \"expanded\": " << plan.expanded
                      << ", \"milliseconds\": "
                      << number(plan.elapsed.value() * 1000.0)
                      << ", \"steps\": [";
                for (std::size_t k = 0; k < plan.steps.size(); ++k)
                {
                    p_out << (k == 0U ? "" : ", ") << quoted(plan.steps[k]);
                }
                p_out << "] }";
            }
            p_out << (planner.plans.empty() ? "]\n" : "\n        ]\n")
                  << "      },\n";
        }
        auto lines = [&p_out](char const* p_name,
                              std::vector<std::string> const& p_lines)
        {
            if (p_lines.empty())
            {
                return;
            }
            p_out << "      \"" << p_name << "\": [";
            for (std::size_t k = 0; k < p_lines.size(); ++k)
            {
                p_out << (k == 0U ? "\n        " : ",\n        ")
                      << quoted(p_lines[k]);
            }
            p_out << "\n      ],\n";
        };
        lines("goals", run.goals);
        lines("story", run.story);
        p_out << "      \"metrics\": {";
        for (std::size_t m = 0; m < run.metrics.size(); ++m)
        {
            auto const& [name, value] = run.metrics[m];
            p_out << (m == 0U ? "" : ", ") << quoted(name) << ": "
                  << (value ? number(*value) : std::string("null"));
        }
        p_out << "},\n      \"assertions\": [";
        for (std::size_t c = 0; c < run.checks.size(); ++c)
        {
            Check const& check = run.checks[c];
            p_out << (c == 0U ? "\n" : ",\n")
                  << "        { \"name\": " << quoted(check.text)
                  << ", \"phase\": " << quoted(toString(check.phase))
                  << ", \"verdict\": " << quoted(toString(check.verdict))
                  << ", \"value\": " << number(check.value)
                  << ", \"expected\": " << quoted(check.expected)
                  << ", \"time\": " << number(check.time.value())
                  << ", \"detail\": " << quoted(check.detail) << " }";
        }
        p_out << (run.checks.empty() ? "]\n" : "\n      ]\n") << "    }";
    }
    p_out << (p_report.runs.empty() ? "]\n}\n" : "\n  ]\n}\n");
}

} // namespace robotik
