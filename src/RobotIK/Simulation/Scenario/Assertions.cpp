// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Assertions.hpp"

#include "RobotIK/Simulation/Assets/Config.hpp"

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
//! Reads a key that says what an unanswered assertion becomes: @c fail (the
//! default) or @c skip.
//! @param p_label Name of the key in the message.
//! @return True for @c skip.
static Result<bool> readSkip(ConfigNode const& p_node,
                             std::string const& p_key,
                             std::string const& p_label)
{
    std::string const text = p_node.text(p_key);
    if (!text.empty() && text != "fail" && text != "skip")
    {
        return failure(p_label + " must be fail (default) or skip");
    }
    return text == "skip";
}

// -----------------------------------------------------------------------------
//! Reads a time in seconds.
static Result<void> readTime(ConfigNode const& p_node,
                             std::string const& p_key,
                             AssertionPhase p_phase,
                             AssertionSpec& p_spec)
{
    double time = 0.0;
    ROBOTIK_TRY_ASSIGN(time, p_node.number(p_key, 0.0));
    p_spec.phase = p_phase;
    p_spec.time = Seconds(time);
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c response: a trigger, and what must follow it.
static Result<void> readResponse(ConfigNode const& p_node,
                                 AssertionSpec& p_spec)
{
    ConfigNode const& response = p_node.at("response");
    ROBOTIK_TRY(response.checkKeys(
        { "trigger", "then", "within", "open_at_end" }, "response"));
    double within = 0.0;
    ROBOTIK_TRY_ASSIGN(within, response.number("within", -1.0));
    p_spec.phase = AssertionPhase::Response;
    p_spec.time = Seconds(within);
    p_spec.then = response.text("then");
    bool const alone = p_spec.condition.empty();
    p_spec.condition = response.text("trigger");
    if (p_spec.condition.empty() || p_spec.then.empty() || !(within >= 0.0) ||
        !alone)
    {
        return failure("a response takes a trigger, a then and a within "
                       "(seconds, 0 or more), and no condition");
    }
    ROBOTIK_TRY_ASSIGN(
        p_spec.skip_open_at_end,
        readSkip(response, "open_at_end", "response.open_at_end"));
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c sequence: conditions that become true in this order.
static Result<void> readSequence(ConfigNode const& p_node,
                                 AssertionSpec& p_spec)
{
    p_spec.phase = AssertionPhase::Sequence;
    p_spec.sequence = p_node.strings("sequence");
    if (p_spec.sequence.size() < 2U || !p_spec.condition.empty())
    {
        return failure(
            "a sequence lists two conditions or more, and no condition");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads when the condition is judged.
static Result<void> readPhase(ConfigNode const& p_node, AssertionSpec& p_spec)
{
    bool eventually = false;
    ROBOTIK_TRY_ASSIGN(eventually, p_node.flag("eventually", false));
    if (p_node.has("response"))
    {
        return readResponse(p_node, p_spec);
    }
    if (p_node.has("sequence"))
    {
        return readSequence(p_node, p_spec);
    }
    if (p_node.has("at"))
    {
        return readTime(p_node, "at", AssertionPhase::At, p_spec);
    }
    if (p_node.has("within"))
    {
        return readTime(p_node, "within", AssertionPhase::Within, p_spec);
    }
    std::string const phase = eventually ? "eventually" : p_node.text("phase");
    if (phase.empty() || phase == "end")
    {
        p_spec.phase = AssertionPhase::End;
    }
    else if (phase == "eventually")
    {
        p_spec.phase = AssertionPhase::Eventually;
    }
    else if (phase == "always")
    {
        p_spec.phase = AssertionPhase::Always;
    }
    else
    {
        return failure("phase must be always, end or eventually (or use at:, "
                       "within:, sequence:)");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c for: how long an @c always may be false.
static Result<void> readTolerance(ConfigNode const& p_node,
                                  AssertionSpec& p_spec)
{
    if (!p_node.has("for"))
    {
        return success();
    }
    if (p_spec.phase != AssertionPhase::Always)
    {
        return failure("for: is a tolerance of phase: always only");
    }
    double tolerance = 0.0;
    ROBOTIK_TRY_ASSIGN(tolerance, p_node.number("for", 0.0));
    if (!(tolerance >= 0.0))
    {
        return failure("for: is a duration in seconds, 0 or more");
    }
    p_spec.tolerance = Seconds(tolerance);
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
    ROBOTIK_TRY(p_node.checkKeys({ "name",
                                   "condition",
                                   "phase",
                                   "at",
                                   "within",
                                   "eventually",
                                   "sequence",
                                   "response",
                                   "when",
                                   "for",
                                   "unknown",
                                   "stop" },
                                 "assertion"));
    spec.condition = p_node.text("condition");
    ROBOTIK_TRY_ASSIGN(spec.stop, p_node.flag("stop", false));
    ROBOTIK_TRY(readPhase(p_node, spec));
    ROBOTIK_TRY(readTolerance(p_node, spec));
    ROBOTIK_TRY_ASSIGN(spec.skip_unknown,
                       readSkip(p_node, "unknown", "unknown:"));
    if (spec.phase != AssertionPhase::Sequence && spec.condition.empty())
    {
        return failure("an assertion needs a condition");
    }
    spec.when = p_node.text("when");
    if (!spec.when.empty() && spec.stop)
    {
        return failure("when: is judged at the end of the run: it does not go "
                       "with stop: true");
    }
    spec.name = p_node.text("name");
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
