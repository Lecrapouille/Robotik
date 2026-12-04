// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Package/Scenario/Assertions.hpp"

#include "RobotIK/Common/Config.hpp"

#include <algorithm>
#include <map>
#include <sstream>

namespace robotik
{

// -----------------------------------------------------------------------------
/// A duration for the messages: "5 s", "2.5 s".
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
    std::string const phase = p_node.text("phase");
    bool eventually = false;
    ROBOTIK_TRY_ASSIGN(eventually, p_node.flag("eventually", false));
    double time = 0.0;
    if (p_node.has("response"))
    {
        ConfigNode const& response = p_node.at("response");
        ROBOTIK_TRY(response.checkKeys(
            { "trigger", "then", "within", "open_at_end" }, "response"));
        spec.phase = AssertionPhase::Response;
        spec.condition = response.text("trigger");
        spec.then = response.text("then");
        ROBOTIK_TRY_ASSIGN(time, response.number("within", -1.0));
        if (spec.condition.empty() || spec.then.empty() || !(time >= 0.0) ||
            !p_node.text("condition").empty())
        {
            return failure("a response takes a trigger, a then and a within "
                           "(seconds, 0 or more), and no condition");
        }
        spec.time = Seconds(time);
        if (std::string const open = response.text("open_at_end");
            open == "skip")
        {
            spec.skip_open_at_end = true;
        }
        else if (!open.empty() && open != "fail")
        {
            return failure("response.open_at_end must be fail (default) or "
                           "skip");
        }
    }
    else if (p_node.has("sequence"))
    {
        spec.phase = AssertionPhase::Sequence;
        spec.sequence = p_node.strings("sequence");
        if (spec.sequence.size() < 2U || !spec.condition.empty())
        {
            return failure(
                "a sequence lists two conditions or more, and no condition");
        }
    }
    else if (p_node.has("at"))
    {
        spec.phase = AssertionPhase::At;
        ROBOTIK_TRY_ASSIGN(time, p_node.number("at", 0.0));
        spec.time = Seconds(time);
    }
    else if (p_node.has("within"))
    {
        spec.phase = AssertionPhase::Within;
        ROBOTIK_TRY_ASSIGN(time, p_node.number("within", 0.0));
        spec.time = Seconds(time);
    }
    else if (eventually || phase == "eventually")
    {
        spec.phase = AssertionPhase::Eventually;
    }
    else if (phase == "always")
    {
        spec.phase = AssertionPhase::Always;
    }
    else if (phase.empty() || phase == "end")
    {
        spec.phase = AssertionPhase::End;
    }
    else
    {
        return failure("phase must be always, end or eventually (or use at:, "
                       "within:, sequence:)");
    }
    if (p_node.has("for"))
    {
        if (spec.phase != AssertionPhase::Always)
        {
            return failure("for: is a tolerance of phase: always only");
        }
        double tolerance = 0.0;
        ROBOTIK_TRY_ASSIGN(tolerance, p_node.number("for", 0.0));
        if (!(tolerance >= 0.0))
        {
            return failure("for: is a duration in seconds, 0 or more");
        }
        spec.tolerance = Seconds(tolerance);
    }
    if (std::string const unknown = p_node.text("unknown"); unknown == "skip")
    {
        spec.skip_unknown = true;
    }
    else if (!unknown.empty() && unknown != "fail")
    {
        return failure("unknown: must be fail (default) or skip");
    }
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
        if (spec.phase == AssertionPhase::Sequence)
        {
            spec.name = "sequence";
        }
        else if (spec.phase == AssertionPhase::Response)
        {
            spec.name = spec.condition + " -> " + spec.then;
        }
        else
        {
            spec.name = spec.condition;
        }
    }
    return spec;
}

// -----------------------------------------------------------------------------
/// The entries of @p_entry for each combination of the values of its
/// @c for_each, @c ${name} replaced; the entry itself when it has none.
static Result<std::vector<ConfigNode>> expanded(ConfigNode const& p_entry)
{
    if (!p_entry.isMap() || !p_entry.has("for_each"))
    {
        return std::vector<ConfigNode>{ p_entry };
    }
    ConfigNode const& names = p_entry.at("for_each");
    if (!names.isMap() || names.entries().empty())
    {
        return failure("for_each takes a map: { name: [values] }");
    }
    ConfigNode body;
    for (auto const& [key, value] : p_entry.entries())
    {
        if (key != "for_each")
        {
            body.put(key, value);
        }
    }
    // One map of values per combination, the last name changing first.
    std::vector<std::map<std::string, ConfigNode, std::less<>>> combinations(
        1U);
    for (auto const& [name, values] : names.entries())
    {
        if (!values.isSequence() || values.items().empty())
        {
            return failure("for_each." + name + " takes a list of values");
        }
        std::vector<std::map<std::string, ConfigNode, std::less<>>> next;
        for (auto const& combination : combinations)
        {
            for (ConfigNode const& value : values.items())
            {
                auto more = combination;
                more.emplace(name, value);
                next.push_back(std::move(more));
            }
        }
        combinations = std::move(next);
    }
    std::vector<ConfigNode> entries;
    for (auto const& combination : combinations)
    {
        ConfigNode entry;
        ROBOTIK_TRY_ASSIGN(
            entry,
            substitute(body,
                       [&combination](std::string_view p_name)
                           -> Result<std::optional<ConfigNode>>
                       {
                           auto const found = combination.find(p_name);
                           if (found == combination.end())
                           {
                               return std::optional<ConfigNode>();
                           }
                           return std::optional<ConfigNode>(found->second);
                       }));
        entries.push_back(std::move(entry));
    }
    return entries;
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
        Result<std::vector<ConfigNode>> entries = expanded(item);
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
    if (check.verdict != Check::Verdict::Pending)
    {
        return;
    }

    if (spec.phase == AssertionPhase::Sequence)
    {
        std::size_t& next = m_progress[p_index];
        // The next expected condition may become true; a later one must not
        // become true first.
        while (next < spec.sequence.size())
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
            ++next;
        }
        for (std::size_t later = next + 1U; later < spec.sequence.size();
             ++later)
        {
            if (p_probe(m_first[p_index] + later).holds)
            {
                fail(check,
                     p_now,
                     "'" + spec.sequence[later] + "' before '" +
                         spec.sequence[next] + "'");
                return;
            }
        }
        check.time = p_now;
        check.value = static_cast<double>(next);
        check.holds = next == spec.sequence.size();
        check.detail = std::to_string(next) + "/" +
                       std::to_string(spec.sequence.size()) + " reached";
        if (check.holds)
        {
            check.verdict = Check::Verdict::Passed;
        }
        else if (p_final)
        {
            fail(check, p_now, "'" + spec.sequence[next] + "' never came");
        }
        return;
    }

    if (spec.phase == AssertionPhase::Response)
    {
        judgeResponse(p_index, p_now, p_probe, p_final);
        return;
    }

    if (spec.phase == AssertionPhase::At && p_now < spec.time && !p_final)
    {
        return;
    }
    Evaluation const measured = p_probe(m_first[p_index]);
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
    check.expected = measured.expected;
    check.detail = measured.detail;
    check.time = p_now;
    if (!measured.known)
    {
        fail(check, p_now, {});
        return;
    }

    switch (spec.phase)
    {
        case AssertionPhase::Always:
            judgeAlways(p_index, p_now, measured.holds, p_final);
            break;
        case AssertionPhase::End:
            if (p_final)
            {
                check.verdict = measured.holds ? Check::Verdict::Passed
                                               : Check::Verdict::Failed;
            }
            break;
        case AssertionPhase::At:
            if (p_now < spec.time)
            {
                fail(check,
                     p_now,
                     "the run ended before " +
                         std::to_string(spec.time.value()) + " s");
            }
            else
            {
                check.verdict = measured.holds ? Check::Verdict::Passed
                                               : Check::Verdict::Failed;
            }
            break;
        case AssertionPhase::Within:
            if (measured.holds && p_now <= spec.time)
            {
                check.verdict = Check::Verdict::Passed;
            }
            else if (p_now > spec.time || p_final)
            {
                fail(check,
                     p_now,
                     check.detail + ", not true within " +
                         std::to_string(spec.time.value()) + " s");
            }
            break;
        case AssertionPhase::Eventually:
            if (measured.holds)
            {
                check.verdict = Check::Verdict::Passed;
            }
            else if (p_final)
            {
                fail(check, p_now, check.detail + ", never true");
            }
            break;
        case AssertionPhase::Sequence:
        case AssertionPhase::Response:
            break;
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
