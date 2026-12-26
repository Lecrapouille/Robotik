// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Assertions.hpp
//! Describes what a scenario checks and when each check is made.
//!
//! @code
//! assertions:
//!   - controller.success                       # shorthand: phase end
//!   - { condition: (== (collision_count robot) 0), phase: always }
//!   - { condition: (< (pose_error easel) 0.002), phase: always }
//!   - { condition: (inside red_cube box), phase: end }
//!   - { condition: (< (distance robot.tcp red_cube) 0.05), within: 5.0 }
//!   - { condition: (< (belief_error red_cube) 0.01), phase: always,
//!       for: 0.5, unknown: skip }
//!   - { condition: (holding gripper), eventually: true }
//!   - { condition: "time > 1", at: 2.0 }
//!   - name: attached before painting
//!     sequence:
//!       - (tool_is_attached brush robot.flange)
//!       - (skill_started mark)
//!   - { condition: (joint_limits_respected robot), phase: always,
//!       stop: true }
//!   # Judged only in the runs where the host is absent (an input):
//!   - { condition: (said robot host_absent), eventually: true,
//!       when: (input host_here false) }
//!   # Each time the robot asks, the visitor answers within 5 s:
//!   - response: { trigger: (asked robot name), then: (told woman name),
//!                 within: 5 }
//!   # One assertion per value, expanded at load:
//!   - for_each: { slot: [name, host, time] }
//!     condition: (told woman ${slot})
//!     eventually: true
//! @endcode
//!
//! A failed assertion keeps its measured value, the expected bound and the
//! simulated time; it does not stop the run unless it says @c stop: true.
//!
//! @par Contract
//! - Promises: assertions only read metrics and truth queries; @c readAssertion
//!   returns a @c Result.
//! - Expects: conditions name metrics the scenario logic or the cell publish.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Condition.hpp"

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

class ConfigNode;

// ****************************************************************************
//! When a condition is judged.
// ****************************************************************************
enum class AssertionPhase : std::uint8_t
{
    Always,     //!< Must hold at every step; the first breach fails it.
    End,        //!< Judged when the run ends (shown live meanwhile).
    At,         //!< Judged once, at @ref AssertionSpec::time.
    Within,     //!< Must become true before @ref AssertionSpec::time.
    Eventually, //!< Must become true before the run ends.
    Sequence,   //!< Conditions must first become true in the listed order.
    Response,   //!< Each rising edge of a trigger needs an answer in time.
};

// ----------------------------------------------------------------------------
//! @param p_phase Phase to name.
//! @return Its name, for reports.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(AssertionPhase p_phase);

// ****************************************************************************
//! One declared assertion, as written in the scenario.
//!
//! @code
//! robotik::AssertionSpec spec;
//! spec.condition = "(== (collision_count robot) 0)";
//! spec.phase = robotik::AssertionPhase::Always;
//! spec.stop = true;
//! @endcode
// ****************************************************************************
struct AssertionSpec
{
    //! Shown in reports; the condition by default.
    std::string name;
    //! When the condition is judged.
    AssertionPhase phase = AssertionPhase::End;
    //! Empty for a sequence.
    std::string condition;
    //! Conditions of a @ref AssertionPhase::Sequence, in order.
    std::vector<std::string> sequence;
    //! Instant of @ref AssertionPhase::At, deadline of Within, delay of
    //! the answer of a Response.
    Seconds time{};
    //! @ref AssertionPhase::Response only: the answer that must hold after
    //! each rising edge of @ref condition (the trigger).
    std::string then;
    //! @ref AssertionPhase::Response only: a trigger still waiting for its
    //! answer when the run ends is not judged (@c open_at_end: @c skip),
    //! instead of failing.
    bool skip_open_at_end = false;
    //! A condition judged at the end of the run (@c when:): when it is
    //! false, the assertion does not apply to this run, whatever it
    //! measured (@ref Check::Verdict::NotApplicable). Empty: it applies.
    std::string when;
    //! @ref AssertionPhase::Always only: how long the condition may stay
    //! false in a row before it fails (@c for: in YAML). For the short
    //! transients of a belief: the label one step late, a perception
    //! latency.
    Seconds tolerance{};
    //! A step where the condition has no answer is not judged (@c unknown:
    //! @c skip), instead of failing it. A condition never answered still
    //! fails at the end.
    bool skip_unknown = false;
    //! A failure ends the run.
    bool stop = false;
};

// ----------------------------------------------------------------------------
//! Reads one entry of @c assertions:.
//! @param p_node A string (shorthand for phase end) or a map, see the file
//!   doc.
//! @return The assertion; fails on an invalid entry.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<AssertionSpec> readAssertion(ConfigNode const& p_node);

// ----------------------------------------------------------------------------
//! Reads a list of assertions (@c assertions:), with the @c for_each of an
//! entry expanded: one assertion per value, @c ${name} replaced in its
//! texts (with several names, one per combination).
//! @param p_node The list.
//! @return The assertions, in the order of the file; fails on an invalid
//!   entry, naming its number.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::vector<AssertionSpec>>
readAssertions(ConfigNode const& p_node);

// ****************************************************************************
//! State of one assertion.
//!
//! @code
//! for (robotik::Check const& c : engine.checks())
//!     if (c.verdict == robotik::Check::Verdict::Failed)
//!         std::cout << c.text << ": " << c.detail << ", expected " <<
//!         c.expected
//!                   << " at " << c.time.value() << " s\n";
//! @endcode
// ****************************************************************************
struct Check
{
    // ------------------------------------------------------------------------
    //! Final or temporary result.
    // ------------------------------------------------------------------------
    enum class Verdict : std::uint8_t
    {
        Pending,       //!< Not judged yet.
        Passed,        //!< Judged true.
        Failed,        //!< Judged false.
        NotApplicable, //!< Its @c when: was false: it says nothing of this run.
    };

    //! Name of the assertion, shown in reports.
    std::string text;
    //! When the condition is judged.
    AssertionPhase phase = AssertionPhase::End;
    //! Current verdict.
    Verdict verdict = Verdict::Pending;
    //! Last evaluation: the condition holds now.
    bool holds = false;
    //! Value measured at the verdict (or the last one while pending).
    double value = 0.0;
    //! Right-hand side, e.g. "< 0.002".
    std::string expected;
    //! "name = value", or why it failed.
    std::string detail;
    //! Simulated time of the verdict, or of the last evaluation.
    Seconds time{};
};

//! @return True to show it green in a live view: passed, or pending and
//!   holding now.
[[nodiscard]] inline bool ok(Check const& p_check)
{
    return p_check.verdict == Check::Verdict::Passed ||
           (p_check.verdict == Check::Verdict::Pending && p_check.holds);
}

//! @return True when the verdict does not fail the run: passed, or not
//!   applicable.
[[nodiscard]] inline bool accepted(Check const& p_check)
{
    return p_check.verdict == Check::Verdict::Passed ||
           p_check.verdict == Check::Verdict::NotApplicable;
}

// ----------------------------------------------------------------------------
//! @param p_verdict Verdict to name.
//! @return Its name, for reports.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(Check::Verdict p_verdict);

//! Evaluates condition number @c i of @ref AssertionEngine::conditions on the
//! current state; the caller compiles them once (see Condition.hpp).
using ConditionProbe = std::function<Evaluation(std::size_t)>;

// ****************************************************************************
//! Judges a scenario's assertions over a run.
//!
//! Checks can apply throughout a run or at chosen times. A collision must never
//! occur; a tool may need to arrive within five seconds. Skills may need to
//! finish in order. The engine supports @c always, @c at, @c within, @c
//! eventually and @c sequence. It updates the results after every step, so the
//! interface can show changes during the run. @ref Simulation owns and updates
//! the engine. Scenario files define the checks; plugin C++ code provides
//! measurements.
//!
//! The engine reads no text: it asks the caller for the value of condition
//! @c i through a probe, so the conditions are compiled once by the cell.
//! A condition that cannot be measured at a step (a metric not published)
//! counts as unknown, never as false.
//!
//! @code
//! robotik::AssertionEngine engine(scenario.assertions);
//! std::vector<robotik::Condition> compiled;
//! for (std::string const& text : engine.conditions())
//!     compiled.push_back(mission.compile(text).take());
//! auto probe = [&](std::size_t p_condition) {
//!     return robotik::evaluate(compiled[p_condition], mission.metrics());
//! };
//! while (running && !engine.stopRequested())
//!     engine.update(now, probe);
//! engine.conclude(now, probe);
//! bool const ok = engine.passed();
//! @endcode
// ****************************************************************************
class AssertionEngine
{
public:

    AssertionEngine() = default;

    //! @param p_specs Assertions of the scenario.
    explicit AssertionEngine(std::vector<AssertionSpec> p_specs);

    //! Puts every assertion back to pending (episode reset).
    void reset();

    // -------------------------------------------------------------------------
    //! Evaluates the assertions due now (after a step).
    //! @param p_now Simulated time.
    //! @param p_probe Evaluates a condition on the current state.
    // -------------------------------------------------------------------------
    void update(Seconds p_now, ConditionProbe const& p_probe);

    // -------------------------------------------------------------------------
    //! Gives every pending assertion its final verdict (the run ends).
    //! Calling it again changes nothing.
    //! @param p_now Simulated time at the end.
    //! @param p_probe Evaluates a condition on the final state.
    // -------------------------------------------------------------------------
    void conclude(Seconds p_now, ConditionProbe const& p_probe);

    //! @return True once @ref conclude was called.
    [[nodiscard]] bool concluded() const
    {
        return m_concluded;
    }

    //! @return The state of each assertion, aligned with @ref specs.
    [[nodiscard]] std::vector<Check> const& checks() const
    {
        return m_checks;
    }

    //! @return The declared assertions.
    [[nodiscard]] std::vector<AssertionSpec> const& specs() const
    {
        return m_specs;
    }

    // -------------------------------------------------------------------------
    //! @return Every condition of the assertions, in order: the condition of
    //!   each assertion, or the items of a sequence. A @ref ConditionProbe
    //!   receives an index in this list.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> const& conditions() const
    {
        return m_conditions;
    }

    //! @return True when an assertion declared @c stop: true has failed.
    [[nodiscard]] bool stopRequested() const;

    //! @return True when concluded and every assertion passed or does not
    //!   apply (see @ref accepted).
    [[nodiscard]] bool passed() const;

private:

    //! Evaluates assertion @p_index; @p_final gives pending ones a verdict.
    void judge(std::size_t p_index,
               Seconds p_now,
               ConditionProbe const& p_probe,
               bool p_final);
    //! Judges an @c always with its tolerance (@ref AssertionSpec::tolerance).
    void
    judgeAlways(std::size_t p_index, Seconds p_now, bool p_holds, bool p_final);
    //! Judges a condition that is true once, or never: at the end, at a time,
    //! within a time, eventually. The measure is already in @p p_check.
    void judgeOnce(AssertionSpec const& p_spec, Check& p_check, bool p_final);
    //! Judges a @ref AssertionPhase::Sequence.
    void judgeSequence(std::size_t p_index,
                       Seconds p_now,
                       ConditionProbe const& p_probe,
                       bool p_final);
    //! Judges a @ref AssertionPhase::Response.
    void judgeResponse(std::size_t p_index,
                       Seconds p_now,
                       ConditionProbe const& p_probe,
                       bool p_final);
    //! Sets a failed verdict with its reason.
    void fail(Check& p_check, Seconds p_now, std::string p_why);

    //! Declared assertions.
    std::vector<AssertionSpec> m_specs;
    //! State of each assertion.
    std::vector<Check> m_checks;
    //! Next condition expected by each sequence.
    std::vector<std::size_t> m_progress;
    //! Start of the current run of false steps of each @c always (with a
    //! tolerance), or nothing while it holds.
    std::vector<std::optional<Seconds>> m_breach;
    //! The condition had an answer once (for @c unknown: @c skip).
    std::vector<bool> m_answered;
    //! Every condition, see @ref conditions.
    std::vector<std::string> m_conditions;
    //! Index in @ref m_conditions of the first condition of each assertion.
    std::vector<std::size_t> m_first;
    //! Index in @ref m_conditions of the @c when: of each assertion.
    std::vector<std::optional<std::size_t>> m_guard;
    //! Response: the trigger held at the last step.
    std::vector<bool> m_triggered;
    //! Response: the times of the triggers still waiting for their answer.
    std::vector<std::vector<Seconds>> m_open;
    //! Response: how many triggers were answered.
    std::vector<std::size_t> m_answers;
    //! @ref conclude was called.
    bool m_concluded = false;
};

} // namespace robotik
