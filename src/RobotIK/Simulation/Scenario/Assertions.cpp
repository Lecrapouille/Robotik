// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Assertions.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <algorithm>
#include <map>
#include <sstream>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! A duration for the messages: "5 s", "2.5 s".
static std::string seconds(Seconds p_time)
{
    std::ostringstream text;
    text << p_time.value() << " s";
    return text.str();
}

// -----------------------------------------------------------------------------
char const* toString(AssertionPhase p_phase)
{
    switch (p_phase)
    {
        case AssertionPhase::Always:
            return "always";
        case AssertionPhase::End:
            return "end";
        case AssertionPhase::At:
            return "at";
        case AssertionPhase::Within:
            return "within";
        case AssertionPhase::Eventually:
            return "eventually";
        case AssertionPhase::Sequence:
            return "sequence";
        case AssertionPhase::Response:
            return "response";
    }
    return "?";
}

// -----------------------------------------------------------------------------
char const* toString(Check::Verdict p_verdict)
{
    switch (p_verdict)
    {
        case Check::Verdict::Pending:
            return "PENDING";
        case Check::Verdict::Passed:
            return "PASS";
        case Check::Verdict::Failed:
            return "FAIL";
        case Check::Verdict::NotApplicable:
            return "N/A";
    }
    return "?";
}

// -----------------------------------------------------------------------------
//! Reads @c response: a trigger, and what must follow it.
static Result<void> readResponse(ConfigNode const& p_node,
                                 AssertionSpec& p_spec)
{
    bool const alone = p_spec.condition.empty();
    p_spec.phase = AssertionPhase::Response;
    p_spec.time = Seconds(-1.0);
    ROBOTIK_TRY(p_node.read("response",
                            { { "trigger", p_spec.condition },
                              { "then", p_spec.then },
                              { "within", p_spec.time },
                              // A trigger near the end, still without
                              // its answer.
                              { "open_at_end",
                                p_spec.skip_open_at_end,
                                { { "fail", false }, { "skip", true } } } }));
    if (p_spec.condition.empty() || p_spec.then.empty() ||
        !(p_spec.time.value() >= 0.0) || !alone)
    {
        return failure("a response takes a trigger, a then and a within "
                       "(seconds, 0 or more), and no condition");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @return The name of an assertion that has none in the file.
static std::string defaultName(AssertionSpec const& p_spec)
{
    switch (p_spec.phase)
    {
        case AssertionPhase::Sequence:
            return "sequence";
        case AssertionPhase::Response:
            return p_spec.condition + " -> " + p_spec.then;
        default:
            return p_spec.condition;
    }
}

// -----------------------------------------------------------------------------
Result<AssertionSpec> readAssertion(ConfigNode const& p_node)
{
    using Phase = AssertionPhase;
    AssertionSpec spec;
    if (p_node.isScalar())
    {
        spec.condition = p_node.scalar();
        spec.name = spec.condition;
        return spec;
    }
    if (!p_node.isMap())
    {
        return failure("an assertion is a condition or a map");
    }
    // When the condition is judged: a phase, a time (at, within), or
    // eventually: true.
    bool eventually = false;
    std::optional<Seconds> at;
    std::optional<Seconds> within;
    std::optional<Seconds> tolerance;
    ROBOTIK_TRY(p_node.read("assertion",
                            { { "name", spec.name },
                              { "condition", spec.condition },
                              { "phase",
                                spec.phase,
                                { { "always", Phase::Always },
                                  { "end", Phase::End },
                                  { "eventually", Phase::Eventually } } },
                              { "at", at },
                              { "within", within },
                              { "eventually", eventually },
                              // Conditions that become true in this order.
                              { "sequence", spec.sequence },
                              "response",
                              { "when", spec.when },
                              // How long an "always" may be false.
                              { "for", tolerance },
                              // What an unanswered assertion becomes.
                              { "unknown",
                                spec.skip_unknown,
                                { { "fail", false }, { "skip", true } } },
                              { "stop", spec.stop } }));
    if (p_node.has("response"))
    {
        ROBOTIK_TRY(readResponse(p_node.at("response"), spec));
    }
    else if (p_node.has("sequence"))
    {
        spec.phase = Phase::Sequence;
        if (spec.sequence.size() < 2U || !spec.condition.empty())
        {
            return failure(
                "a sequence lists two conditions or more, and no condition");
        }
    }
    else if (at || within)
    {
        spec.phase = at ? Phase::At : Phase::Within;
        spec.time = at ? *at : *within;
    }
    else if (eventually)
    {
        spec.phase = Phase::Eventually;
    }
    if (spec.phase != Phase::Sequence && spec.condition.empty())
    {
        return failure("an assertion needs a condition");
    }
    if (tolerance && spec.phase != Phase::Always)
    {
        return failure("for: is a tolerance of phase: always only");
    }
    spec.tolerance = tolerance.value_or(spec.tolerance);
    if (!(spec.tolerance.value() >= 0.0))
    {
        return failure("for: is a duration in seconds, 0 or more");
    }
    if (!spec.when.empty() && spec.stop)
    {
        return failure("when: is judged at the end of the run: it does not go "
                       "with stop: true");
    }
    if (spec.name.empty())
    {
        spec.name = defaultName(spec);
    }
    return spec;
}

// -----------------------------------------------------------------------------
Result<std::vector<AssertionSpec>> readAssertions(ConfigNode const& p_node)
{
    std::vector<AssertionSpec> specs;
    std::size_t number = 0U;
    for (ConfigNode const& item : p_node.items())
    {
        ++number;
        std::string const where = "assertion " + std::to_string(number) + ": ";
        Result<std::vector<ConfigNode>> entries = expandForEach(item);
        if (!entries)
        {
            return failure(where + entries.error());
        }
        for (ConfigNode const& entry : entries.value())
        {
            Result<AssertionSpec> spec = readAssertion(entry);
            if (!spec)
            {
                return failure(where + spec.error());
            }
            specs.push_back(spec.take());
        }
    }
    return specs;
}

// -----------------------------------------------------------------------------
AssertionEngine::AssertionEngine(std::vector<AssertionSpec> p_specs)
    : m_specs(std::move(p_specs))
{
    for (AssertionSpec const& spec : m_specs)
    {
        m_first.push_back(m_conditions.size());
        if (spec.phase == AssertionPhase::Sequence)
        {
            m_conditions.insert(m_conditions.end(),
                                spec.sequence.begin(),
                                spec.sequence.end());
        }
        else
        {
            m_conditions.push_back(spec.condition);
        }
        if (spec.phase == AssertionPhase::Response)
        {
            m_conditions.push_back(spec.then);
        }
        m_guard.emplace_back();
        if (!spec.when.empty())
        {
            m_guard.back() = m_conditions.size();
            m_conditions.push_back(spec.when);
        }
    }
    reset();
}

// -----------------------------------------------------------------------------
void AssertionEngine::reset()
{
    m_checks.clear();
    for (AssertionSpec const& spec : m_specs)
    {
        Check check;
        check.text = spec.name;
        check.phase = spec.phase;
        if (spec.phase == AssertionPhase::Sequence)
        {
            check.expected = "in order";
        }
        else if (spec.phase == AssertionPhase::Response)
        {
            check.expected = "answer within " + seconds(spec.time);
        }
        m_checks.push_back(std::move(check));
    }
    m_progress.assign(m_specs.size(), 0U);
    m_breach.assign(m_specs.size(), std::nullopt);
    m_answered.assign(m_specs.size(), false);
    m_triggered.assign(m_specs.size(), false);
    m_open.assign(m_specs.size(), {});
    m_answers.assign(m_specs.size(), 0U);
    m_concluded = false;
}

// -----------------------------------------------------------------------------
bool AssertionEngine::stopRequested() const
{
    for (std::size_t i = 0; i < m_specs.size(); ++i)
    {
        if (m_specs[i].stop && m_checks[i].verdict == Check::Verdict::Failed)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
bool AssertionEngine::passed() const
{
    return m_concluded && std::ranges::all_of(m_checks, accepted);
}

// -----------------------------------------------------------------------------
void AssertionEngine::fail(Check& p_check, Seconds p_now, std::string p_why)
{
    p_check.verdict = Check::Verdict::Failed;
    p_check.time = p_now;
    if (!p_why.empty())
    {
        p_check.detail = std::move(p_why);
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::judgeAlways(std::size_t p_index,
                                  Seconds p_now,
                                  bool p_holds,
                                  bool p_final)
{
    AssertionSpec const& spec = m_specs[p_index];
    Check& check = m_checks[p_index];
    std::optional<Seconds>& breach = m_breach[p_index];
    if (p_holds)
    {
        breach.reset();
    }
    else if (!breach)
    {
        breach = p_now;
    }
    // Without a tolerance, the first false step fails; with one, a run of
    // false steps longer than it.
    if (breach &&
        (spec.tolerance <= Seconds{} || p_now - *breach > spec.tolerance))
    {
        fail(check,
             spec.tolerance <= Seconds{} ? p_now : *breach,
             spec.tolerance <= Seconds{}
                 ? std::string{}
                 : check.detail + ", false for more than " +
                       std::to_string(spec.tolerance.value()) + " s");
        return;
    }
    if (p_final)
    {
        check.verdict = Check::Verdict::Passed;
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::judge(std::size_t p_index,
                            Seconds p_now,
                            ConditionProbe const& p_probe,
                            bool p_final)
{
    AssertionSpec const& spec = m_specs[p_index];
    Check& check = m_checks[p_index];
    bool const early =
        spec.phase == AssertionPhase::At && p_now < spec.time && !p_final;
    if (check.verdict != Check::Verdict::Pending || early)
    {
        return;
    }
    if (spec.phase == AssertionPhase::Sequence)
    {
        judgeSequence(p_index, p_now, p_probe, p_final);
        return;
    }
    if (spec.phase == AssertionPhase::Response)
    {
        judgeResponse(p_index, p_now, p_probe, p_final);
        return;
    }
    Evaluation measured = p_probe(m_first[p_index]);
    if (!measured.known && spec.skip_unknown &&
        (!p_final ||
         (spec.phase == AssertionPhase::Always && m_answered[p_index])))
    {
        // Not judged at this step; an always that had answers ends on them.
        check.time = p_now;
        if (p_final)
        {
            judgeAlways(p_index, p_now, true, true);
        }
        return;
    }
    m_answered[p_index] = m_answered[p_index] || measured.known;
    check.holds = measured.holds;
    check.value = measured.value;
    check.expected = std::move(measured.expected);
    check.detail = std::move(measured.detail);
    check.time = p_now;
    if (!measured.known)
    {
        fail(check, p_now, {});
    }
    else if (spec.phase == AssertionPhase::Always)
    {
        judgeAlways(p_index, p_now, measured.holds, p_final);
    }
    else
    {
        judgeOnce(spec, check, p_final);
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::judgeSequence(std::size_t p_index,
                                    Seconds p_now,
                                    ConditionProbe const& p_probe,
                                    bool p_final)
{
    std::vector<std::string> const& steps = m_specs[p_index].sequence;
    Check& check = m_checks[p_index];
    std::size_t& next = m_progress[p_index];
    // The next expected condition may become true; a later one must not
    // become true first.
    for (; next < steps.size(); ++next)
    {
        Evaluation const step = p_probe(m_first[p_index] + next);
        if (!step.known)
        {
            fail(check, p_now, step.detail);
            return;
        }
        if (!step.holds)
        {
            break;
        }
    }
    for (std::size_t later = next + 1U; later < steps.size(); ++later)
    {
        if (p_probe(m_first[p_index] + later).holds)
        {
            fail(check,
                 p_now,
                 "'" + steps[later] + "' before '" + steps[next] + "'");
            return;
        }
    }
    check.time = p_now;
    check.value = static_cast<double>(next);
    check.holds = next == steps.size();
    check.detail =
        std::to_string(next) + "/" + std::to_string(steps.size()) + " reached";
    if (check.holds)
    {
        check.verdict = Check::Verdict::Passed;
    }
    else if (p_final)
    {
        fail(check, p_now, "'" + steps[next] + "' never came");
    }
}

// -----------------------------------------------------------------------------
//! @return Why a condition that had to be true once was not, in words.
static std::string whyNot(AssertionSpec const& p_spec, Check const& p_check)
{
    std::string const limit = std::to_string(p_spec.time.value()) + " s";
    switch (p_spec.phase)
    {
        case AssertionPhase::At:
            return p_check.time < p_spec.time ? "the run ended before " + limit
                                              : std::string();
        case AssertionPhase::Within:
            return p_check.detail + ", not true within " + limit;
        case AssertionPhase::Eventually:
            return p_check.detail + ", never true";
        default:
            return {};
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::judgeOnce(AssertionSpec const& p_spec,
                                Check& p_check,
                                bool p_final)
{
    bool in_time = true; // a true condition counts now
    bool over = p_final; // no later step can make it true
    switch (p_spec.phase)
    {
        case AssertionPhase::At:
            in_time = p_check.time >= p_spec.time;
            over = true;
            break;
        case AssertionPhase::Within:
            in_time = p_check.time <= p_spec.time;
            over = p_final || !in_time;
            break;
        case AssertionPhase::Eventually:
            break;
        default: // the end of the run
            in_time = p_final;
            break;
    }
    if (p_check.holds && in_time)
    {
        p_check.verdict = Check::Verdict::Passed;
    }
    else if (over)
    {
        fail(p_check, p_check.time, whyNot(p_spec, p_check));
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::judgeResponse(std::size_t p_index,
                                    Seconds p_now,
                                    ConditionProbe const& p_probe,
                                    bool p_final)
{
    AssertionSpec const& spec = m_specs[p_index];
    Check& check = m_checks[p_index];
    std::vector<Seconds>& open = m_open[p_index];
    // A condition without answer counts as false here: no trigger, no
    // answer.
    Evaluation const trigger = p_probe(m_first[p_index]);
    bool const triggered = trigger.known && trigger.holds;
    if (triggered && !m_triggered[p_index])
    {
        open.push_back(p_now);
    }
    m_triggered[p_index] = triggered;
    Evaluation const answer = p_probe(m_first[p_index] + 1U);
    if (answer.known && answer.holds && !open.empty())
    {
        check.value = (p_now - open.front()).value();
        m_answers[p_index] += open.size();
        open.clear();
    }
    check.time = p_now;
    check.holds = open.empty();
    check.detail = std::to_string(m_answers[p_index]) + " answered, " +
                   std::to_string(open.size()) + " waiting";
    if (!open.empty() && p_now - open.front() > spec.time)
    {
        fail(check,
             p_now,
             "no answer within " + seconds(spec.time) + " to the trigger at " +
                 seconds(open.front()));
        return;
    }
    if (!p_final)
    {
        return;
    }
    if (!open.empty() && !spec.skip_open_at_end)
    {
        fail(check,
             p_now,
             "the run ended before the answer to the trigger at " +
                 seconds(open.front()));
        return;
    }
    check.verdict = Check::Verdict::Passed;
}

// -----------------------------------------------------------------------------
void AssertionEngine::update(Seconds p_now, ConditionProbe const& p_probe)
{
    if (m_concluded)
    {
        return;
    }
    for (std::size_t i = 0; i < m_specs.size(); ++i)
    {
        judge(i, p_now, p_probe, false);
    }
}

// -----------------------------------------------------------------------------
void AssertionEngine::conclude(Seconds p_now, ConditionProbe const& p_probe)
{
    if (m_concluded)
    {
        return;
    }
    for (std::size_t i = 0; i < m_specs.size(); ++i)
    {
        judge(i, p_now, p_probe, true);
        if (!m_guard[i])
        {
            continue;
        }
        // The guard says whether the assertion speaks of this run at all.
        Check& check = m_checks[i];
        Evaluation const guard = p_probe(*m_guard[i]);
        if (!guard.known)
        {
            fail(check, p_now, "when: " + guard.detail);
        }
        else if (!guard.holds)
        {
            check.verdict = Check::Verdict::NotApplicable;
            check.detail = "when " + m_specs[i].when + " is false";
        }
    }
    m_concluded = true;
}

} // namespace robotik
