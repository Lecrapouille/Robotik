// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RunReport.hpp
//! Saves how a run ended, its checks and measurements, and the information
//! needed to repeat it.
//!
//! Why: a verdict alone says too little. "Passed" with the true poses
//! copied into the beliefs is not "passed" with real detectors; a failure
//! that nobody can replay cannot be fixed. So each run keeps its verdicts
//! beside how real it was and how to play it again. A CI job reads the JSON;
//! a person reads the text.
//!
//! When: the headless host fills one @ref robotik::RunRecord per run (a
//! scenario, or each case and seed of an experiment) after the run ends,
//! then writes the report (@c robotik-run @c --report @c r.json). Nothing
//! here runs during a step.
//!
//! @par Contract
//! - Promises: a report tells how real the run was (physics and perception
//!   fidelity) next to its verdicts, and how to replay it (file, case, seed).
//! - Errors: a stream error is left in the state of the stream.
//! - Limits: RobotIK writes reports, it does not read them back. The JSON
//!   keys have no version number; doc/reference/08-experiment-file.md shows a
//!   report.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Scenario/Assertions.hpp"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Simulation;

// ****************************************************************************
//! One plan of the PDDL planner in a run: when, why, what came out.
//!
//! @code
//! for (robotik::PlanSummary const& plan : record.planner.plans)
//!     std::cout << plan.time << " s (" << plan.cause << "): "
//!               << plan.result << ", " << plan.steps.size() << " steps\n";
//! @endcode
// ****************************************************************************
struct PlanSummary
{
    //! Simulated time of the search.
    Seconds time{ 0.0 };
    //! "start", or what went wrong with the previous plan.
    std::string cause;
    //! Solved, Unsolvable, NoPlanFound, TimedOut, GaveUp or Invalid.
    std::string result;
    //! Ground actions, e.g. "(pick red_cube table)".
    std::vector<std::string> steps;
    //! Number of states the search expanded.
    std::size_t expanded = 0;
    //! Time spent planning (wall clock).
    Seconds elapsed{ 0.0 };
};

// ****************************************************************************
//! What the planner did in a run. Empty without a planner.
//!
//! @code
//! if (record.planner.used && record.planner.replans > 0)
//!     std::cout << "replanned: " << record.planner.failure << '\n';
//! @endcode
// ****************************************************************************
struct PlannerSummary
{
    //! True when the scenario plans.
    bool used = false;
    //! Final state: Succeeded, Failed...
    std::string state;
    //! Number of plans after the first one.
    unsigned replans = 0;
    //! Why it failed, or why it last replanned.
    std::string failure;
    //! Every plan, in order.
    std::vector<PlanSummary> plans;
};

// ****************************************************************************
//! One run of one case with one seed.
//!
//! @code
//! robotik::RunRecord const record =
//!     robotik::captureRun(simulation, "nominal", { "time", "laps" });
//! std::cout << record.case_id << ": " << (record.passed ? "pass" : "FAIL") <<
//! '\n';
//! @endcode
// ****************************************************************************
struct RunRecord
{
    //! Case id in the experiment; empty for a single scenario.
    std::string case_id;
    //! Scenario id.
    std::string scenario;
    //! Seed of the run: replay with it.
    std::uint64_t seed = 0;
    //! Name and value of each input of the scenario: replay with them
    //! (@c robotik-run @c --input name=value).
    std::vector<std::pair<std::string, std::string>> inputs;
    //! How the run ended (e.g. "controller succeeded", "timeout").
    std::string outcome;
    //! Simulated time at the end (s).
    Seconds time{ 0.0 };
    //! True when every assertion holds.
    bool passed = false;
    //! The simulator gave the beliefs of a prop or more (see
    //! @ref PerceptionFidelity).
    bool perception_mock = false;
    //! Perception level of the props, e.g. "truth, red_cube: sensed" (see
    //! @ref PerceptionFidelity).
    std::string perception;
    //! Where the base the skills read comes from: "truth" (a mock) or
    //! "plugin" (see @ref LocalizationFidelity).
    std::string localization;
    //! What the microphones gave: "text", or "meaning" (a mock of the
    //! understanding, see @ref HearingFidelity).
    std::string hearing;
    //! Physics fidelity, e.g. "abstract" or "abstract, red_cube: rigid":
    //! never compare metrics of runs at different levels.
    std::string physics;
    //! How the mobile bases moved: "ideal" or "kinematic" (see
    //! @ref LocomotionFidelity); empty in a world without mobile base.
    std::string locomotion;
    //! Joints whose acceleration and jerk were estimated from their speed,
    //! as @c robot.joint: the world file gave no @c joints: values for them
    //! (see @ref limitsOf). Their moves are cautious, not real.
    std::vector<std::string> estimated_limits;
    //! Verdict of each assertion.
    std::vector<Check> checks;
    //! Name and value; nothing when it could not be measured.
    std::vector<std::pair<std::string, std::optional<double>>> metrics;
    //! Plans and replans of the PDDL planner, if the scenario plans.
    PlannerSummary planner;
    //! Each try to reach a goal of the role, one line each: which recipe or
    //! plan, and how it ended; empty without a role.
    std::vector<std::string> goals;
    //! What the actors of the story did, one line each ("2.40 s arrive:
    //! started"); empty without a story.
    std::vector<std::string> story;
    //! Why the run could not be built or started, if it was not.
    std::string error;
};

// ----------------------------------------------------------------------------
//! Takes a snapshot of a concluded simulation.
//! @param p_simulation Simulation whose run has ended.
//! @param p_case Case id to record.
//! @param p_metrics Names or queries of the values to measure now.
//! @return The record.
// ----------------------------------------------------------------------------
[[nodiscard]] RunRecord captureRun(Simulation const& p_simulation,
                                   std::string p_case,
                                   std::vector<std::string> const& p_metrics);

// ****************************************************************************
//! Every run of an experiment (or the single run of a scenario).
//!
//! The report is what CI keeps: the seed of each run, its outcome, the
//! verdict of each assertion, the metrics, the planner summary and the
//! perception and physics levels used. A failed run can be run again alone
//! from its seed. Headless prints it as text and writes it as JSON
//! (@c --report); the exit code comes from @ref passed.
//!
//! @code
//! robotik::RunReport report;
//! report.experiment = experiment.id;
//! report.runs.push_back(record);
//! robotik::writeText(report, std::cout);
//! std::ofstream json("report.json");
//! robotik::writeJson(report, json);
//! return robotik::passed(report) ? 0 : 2;
//! @endcode
// ****************************************************************************
struct RunReport
{
    //! Experiment id; empty for a single scenario.
    std::string experiment;
    //! Every run, in the order they ran.
    std::vector<RunRecord> runs;
};

// ----------------------------------------------------------------------------
//! @param p_report Report to read.
//! @return True when every run passed.
// ----------------------------------------------------------------------------
[[nodiscard]] bool passed(RunReport const& p_report);

// ----------------------------------------------------------------------------
//! Writes a summary for a human: one line per run, then the failed
//! assertions.
//! @param p_report Report to write.
//! @param p_out Stream receiving the text.
// ----------------------------------------------------------------------------
void writeText(RunReport const& p_report, std::ostream& p_out);

// ----------------------------------------------------------------------------
//! Writes the whole report as JSON (for scripts comparing runs).
//! @param p_report Report to write.
//! @param p_out Stream receiving the JSON.
// ----------------------------------------------------------------------------
void writeJson(RunReport const& p_report, std::ostream& p_out);

} // namespace robotik
