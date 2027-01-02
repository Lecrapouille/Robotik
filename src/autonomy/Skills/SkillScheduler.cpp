// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
char const* toString(SkillState p_state)
{
    switch (p_state)
    {
        case SkillState::Idle:
            return "IDLE";
        case SkillState::Waiting:
            return "WAITING";
        case SkillState::Running:
            return "RUNNING";
        case SkillState::Stopping:
            return "STOPPING";
        case SkillState::Succeeded:
            return "SUCCEEDED";
        case SkillState::Failed:
            return "FAILED";
        case SkillState::Cancelled:
            return "CANCELLED";
    }
    return "?";
}

// -----------------------------------------------------------------------------
char const* toString(SkillReason p_reason)
{
    switch (p_reason)
    {
        case SkillReason::None:
            return "";
        case SkillReason::Busy:
            return "busy";
        case SkillReason::Unavailable:
            return "unavailable";
        case SkillReason::Precondition:
            return "precondition";
        case SkillReason::ResourceLost:
            return "resource lost";
        case SkillReason::Preempted:
            return "preempted";
        case SkillReason::Cancelled:
            return "cancelled";
        case SkillReason::Failed:
            return "failed";
        case SkillReason::Queued:
            return "queued";
        case SkillReason::Preempting:
            return "preempting";
    }
    return "?";
}

// -----------------------------------------------------------------------------
std::string describePriority(Priority p_priority)
{
    static constexpr std::pair<Priority, char const*> BANDS[] = {
        { priority::EMERGENCY, "emergency" },
        { priority::STOP, "stop" },
        { priority::OPERATOR, "operator" },
        { priority::TASK, "task" },
        { priority::INTERACTION, "interaction" },
        { priority::EXPRESSIVE, "expressive" },
        { priority::BACKGROUND, "background" }
    };
    for (auto const& [first, name] : BANDS)
    {
        if (p_priority >= first)
        {
            return p_priority == first ? std::string(name)
                                       : std::string(name) + " + " +
                                             std::to_string(p_priority - first);
        }
    }
    return "background - " + std::to_string(-p_priority);
}

// -----------------------------------------------------------------------------
std::string describeReason(SkillRun const& p_run,
                           SkillScheduler const& p_skills)
{
    std::string text = toString(p_run.reason);
    if (p_run.reason == SkillReason::Failed && !p_run.failure.code.empty())
    {
        return text + ": " + p_run.failure.code;
    }
    if (p_run.blocker != NO_RESOURCE)
    {
        text += ": " + p_skills.resources().name(p_run.blocker);
    }
    if (p_run.other != NO_SKILL)
    {
        text += p_run.reason == SkillReason::Preempted ? ", by " : ", held by ";
        text += p_skills.name(p_run.other);
    }
    return text;
}

// -----------------------------------------------------------------------------
//! The stops stay above everything: a skill of a plugin cannot refuse them.
static void checkPriority(SkillSpec const& p_spec)
{
    if (p_spec.priority >= priority::STOP && !p_spec.urgent)
    {
        throw std::invalid_argument(
            "Skill '" + p_spec.name + "': the priority " +
            std::to_string(p_spec.priority) +
            " is for the stops (urgent), use priority::OPERATOR or less");
    }
}

// -----------------------------------------------------------------------------
SkillMaker instantAction(std::function<Result<void>(Args)> p_action)
{
    if (!p_action)
    {
        throw std::invalid_argument("instantAction needs a callback");
    }

    // The maker receives a temporary argument list. Keep the names, never
    // the span into the parser's storage. Only tick may change the world.
    class InstantCellAction final: public CellSkill
    {
    public:

        // -----------------------------------------------------------------------------
        InstantCellAction(std::function<Result<void>(Args)> p_call, Args p_args)
            : m_call(std::move(p_call)), m_args(p_args.begin(), p_args.end())
        {
        }

        // -----------------------------------------------------------------------------
        Status tick(CellContext&, Seconds) override
        {
            Result<void> const done = m_call(m_args);
            return done ? Status::SUCCESS : fail("refused", done.error());
        }

    private:

        std::function<Result<void>(Args)> m_call;
        std::vector<std::string> m_args;
    };

    return [call = std::move(p_action)](Args p_args)
    { return std::make_unique<InstantCellAction>(call, p_args); };
}

// -----------------------------------------------------------------------------
SkillScheduler::SkillScheduler(ResourceManager& p_resources)
    : m_resources(p_resources)
{
}

SkillScheduler::~SkillScheduler() = default;

// -----------------------------------------------------------------------------
void SkillScheduler::useRobots(
    std::function<Robot const*(std::string const&)> p_find)
{
    m_find_robot = std::move(p_find);
}

// -----------------------------------------------------------------------------
SkillId SkillScheduler::add(SkillSpec p_description,
                            std::unique_ptr<SkillBase> p_skill)
{
    p_description.name = toString(parseSkillCall(p_description.name));
    if (find(p_description.name) != NO_SKILL)
    {
        throw std::invalid_argument("Duplicated skill '" + p_description.name +
                                    "'");
    }
    checkPriority(p_description);
    bool const drives_robot = p_skill->drivesRobot();

    Robot const* const robot = drives_robot && m_find_robot
                                   ? m_find_robot(p_description.robot)
                                   : nullptr;
    // The author wrote no resource: the skill says what it commands.
    if (p_description.resources.empty() && robot != nullptr)
    {
        p_description.resources = p_skill->listNeeds(*robot);
    }
    p_description.resources = normalize(p_description.resources);
    if (p_description.resources.size() > ResourceLease::CAPACITY)
    {
        throw std::invalid_argument("Skill '" + p_description.name +
                                    "' needs too many resources");
    }
    for (ResourceRequirement const& requirement : p_description.resources)
    {
        if (requirement.id >= m_resources.countResources())
        {
            throw std::invalid_argument("Skill '" + p_description.name +
                                        "' needs an unknown resource");
        }
    }

    // A skill of the cell has no robot, nor a condition that reads one.
    if (!drives_robot && !p_description.robot.empty())
    {
        throw std::logic_error("Skill '" + p_description.name +
                               "' is a skill of the cell: it drives no "
                               "robot, so its robot must stay empty");
    }
    if (!drives_robot && !p_description.preconditions.empty())
    {
        throw std::logic_error("Skill '" + p_description.name +
                               "' is a skill of the cell: a precondition "
                               "reads a robot, and it has none");
    }
    if (robot != nullptr)
    {
        p_skill->runPrepare(*robot);
    }
    Entry& entry =
        m_entries.emplace_back(std::move(p_skill), std::move(p_description));
    // Their memory now: a run then starts and ends without an allocation.
    entry.ended.reserve(KEPT_ENDS);
    entry.queued.reserve(KEPT_ENDS);
    m_queue.reserve(m_entries.size());
    m_victims.reserve(m_entries.size());
    if (m_trace_limit != 0U && m_trace_limit < 2U * m_entries.size() + 2U)
    {
        limitTrace(m_trace_limit);
    }
    return static_cast<SkillId>(m_entries.size() - 1U);
}

// -----------------------------------------------------------------------------
SkillCall parseSkillCall(std::string_view p_text)
{
    std::size_t const open = p_text.find('(');
    if (open == std::string_view::npos || !p_text.ends_with(')'))
    {
        return { std::string(p_text), {} };
    }
    SkillCall call{ std::string(p_text.substr(0U, open)), {} };
    std::string_view rest = p_text.substr(open + 1U);
    if (rest.find_first_not_of(' ') == rest.size() - 1U)
    {
        return call; // Home()
    }
    while (!rest.empty())
    {
        std::size_t const end = rest.find_first_of(",)");
        std::string_view arg = rest.substr(0U, end);
        arg.remove_prefix(std::min(arg.find_first_not_of(' '), arg.size()));
        arg.remove_suffix(arg.size() - (arg.find_last_not_of(' ') + 1U));
        call.args.emplace_back(arg);
        rest.remove_prefix(end + 1U);
    }
    return call;
}

// -----------------------------------------------------------------------------
std::string toString(SkillCall const& p_call)
{
    return p_call.args.empty() ? p_call.name
                               : p_call.name + "(" + joined(p_call.args) + ")";
}

// -----------------------------------------------------------------------------
void SkillScheduler::add(SkillSpec p_description, SkillMaker p_maker)
{
    SkillCall const call = parseSkillCall(p_description.name);
    if (call.args.empty() ||
        !std::ranges::all_of(call.args,
                             [](std::string const& p_arg)
                             { return p_arg.starts_with('?'); }))
    {
        throw std::invalid_argument(
            "Skill '" + p_description.name +
            "': a skill that serves every object names its variables, as in "
            "Pick(?cup)");
    }
    checkPriority(p_description);
    if (!p_description.description.empty())
    {
        throw std::invalid_argument(
            "Skill '" + p_description.name +
            "' has a description, but a person cannot ask for a skill with "
            "arguments: bind a dialog tool instead");
    }
    if (findTemplate(p_description.name) != m_templates.size())
    {
        throw std::invalid_argument("Duplicated skill '" + p_description.name +
                                    "'");
    }
    m_templates.push_back(std::move(p_description));
    m_makers.push_back(std::move(p_maker));
}

// -----------------------------------------------------------------------------
std::size_t SkillScheduler::findTemplate(std::string_view p_name) const
{
    SkillCall const call = parseSkillCall(p_name);
    return static_cast<std::size_t>(
        std::ranges::find_if(m_templates,
                             [&call](SkillSpec const& p_spec)
                             {
                                 SkillCall const known =
                                     parseSkillCall(p_spec.name);
                                 return known.name == call.name &&
                                        known.args.size() == call.args.size();
                             }) -
        m_templates.begin());
}

// -----------------------------------------------------------------------------
bool SkillScheduler::serves(std::string_view p_name) const
{
    return find(p_name) != NO_SKILL ||
           findTemplate(p_name) != m_templates.size();
}

// -----------------------------------------------------------------------------
SkillId SkillScheduler::obtain(std::string_view p_name)
{
    if (SkillId const id = find(p_name); id != NO_SKILL)
    {
        return id;
    }
    std::size_t const k = findTemplate(p_name);
    if (k == m_templates.size())
    {
        return NO_SKILL;
    }
    SkillCall const call = parseSkillCall(p_name);
    std::unique_ptr<SkillBase> skill = m_makers[k](call.args);
    if (skill == nullptr)
    {
        return NO_SKILL;
    }
    SkillSpec description = m_templates[k];
    description.name = toString(call);
    return add(std::move(description), std::move(skill));
}

// -----------------------------------------------------------------------------
bool SkillScheduler::canObtain(std::string_view p_name) const
{
    if (find(p_name) != NO_SKILL)
    {
        return true;
    }
    std::size_t const k = findTemplate(p_name);
    return k != m_templates.size() &&
           m_makers[k](parseSkillCall(p_name).args) != nullptr;
}

// -----------------------------------------------------------------------------
SkillId SkillScheduler::find(std::string_view p_name) const
{
    std::string const name = toString(parseSkillCall(p_name));
    auto const found = std::ranges::find_if(
        m_entries,
        [&name](Entry const& p_entry) { return p_entry.spec.name == name; });
    return found == m_entries.end()
               ? NO_SKILL
               : static_cast<SkillId>(found - m_entries.begin());
}

// -----------------------------------------------------------------------------
SkillId SkillScheduler::holder(ResourceId p_resource) const
{
    OwnerId const owner = m_resources.owner(p_resource);
    auto const found =
        std::ranges::find_if(m_entries,
                             [owner](Entry const& p_entry) noexcept
                             { return p_entry.lease.owner() == owner; });
    return owner == NO_OWNER || found == m_entries.end()
               ? NO_SKILL
               : static_cast<SkillId>(found - m_entries.begin());
}

// -----------------------------------------------------------------------------
Precondition const* SkillScheduler::precondition(SkillId p_id) const
{
    Entry const& entry = m_entries[p_id];
    return entry.run.reason == SkillReason::Precondition
               ? &entry.spec.preconditions[entry.run.precondition]
               : nullptr;
}

// -----------------------------------------------------------------------------
//! True from the request to the end of a run.
static bool isActive(SkillState p_state) noexcept
{
    return p_state == SkillState::Waiting || p_state == SkillState::Running ||
           p_state == SkillState::Stopping;
}

// -----------------------------------------------------------------------------
RunId SkillScheduler::request(std::string_view p_name)
{
    SkillId const id = obtain(p_name);
    return id == NO_SKILL ? NO_RUN : request(id);
}

// -----------------------------------------------------------------------------
RunId SkillScheduler::request(SkillId p_id)
{
    Entry& entry = m_entries[p_id];
    std::uint32_t const generation = ++entry.requested;
    if (isActive(entry.run.state))
    {
        // One run at a time: this one waits for the end of the current one.
        entry.queued.push_back(generation);
    }
    else
    {
        enqueue(p_id, generation);
    }
    return { p_id, generation };
}

// -----------------------------------------------------------------------------
void SkillScheduler::enqueue(SkillId p_id, std::uint32_t p_generation)
{
    m_entries[p_id].run = { .generation = p_generation,
                            .state = SkillState::Waiting,
                            .order = m_order++ };
    changed(p_id, SkillState::Waiting);
}

// -----------------------------------------------------------------------------
void SkillScheduler::keepEnd(SkillId p_id, RunEnd p_end)
{
    std::vector<RunEnd>& ends = m_entries[p_id].ended;
    if (ends.size() >= KEPT_ENDS)
    {
        ends.erase(ends.begin());
    }
    ends.push_back(std::move(p_end));
}

// -----------------------------------------------------------------------------
SkillScheduler::RunView SkillScheduler::view(RunId p_run) const
{
    if (p_run.skill >= m_entries.size() || p_run.generation == 0U)
    {
        return {};
    }
    Entry const& entry = m_entries[p_run.skill];
    if (p_run.generation == entry.run.generation)
    {
        return { entry.run.state,
                 entry.run.reason,
                 entry.run.reason == SkillReason::Failed
                     ? &entry.skill->failure()
                     : nullptr };
    }
    if (std::ranges::find(entry.queued, p_run.generation) != entry.queued.end())
    {
        return { SkillState::Waiting, SkillReason::Queued, nullptr };
    }
    auto const end =
        std::ranges::find(entry.ended, p_run.generation, &RunEnd::generation);
    return end == entry.ended.end()
               ? RunView{}
               : RunView{ end->state, end->reason, &end->failure };
}

// -----------------------------------------------------------------------------
SkillState SkillScheduler::state(RunId p_run) const
{
    return view(p_run).state;
}

// -----------------------------------------------------------------------------
SkillReason SkillScheduler::reason(RunId p_run) const
{
    return view(p_run).reason;
}

// -----------------------------------------------------------------------------
SkillFailure const& SkillScheduler::failure(RunId p_run) const
{
    static SkillFailure const NONE{};
    SkillFailure const* const failure = view(p_run).failure;
    return failure != nullptr ? *failure : NONE;
}

// -----------------------------------------------------------------------------
void SkillScheduler::cancel(RunId p_run)
{
    if (p_run.skill >= m_entries.size())
    {
        return;
    }
    Entry& entry = m_entries[p_run.skill];
    if (auto const it = std::ranges::find(entry.queued, p_run.generation);
        it != entry.queued.end())
    {
        entry.queued.erase(it);
        keepEnd(p_run.skill,
                { p_run.generation,
                  SkillState::Cancelled,
                  SkillReason::Cancelled });
        return;
    }
    if (p_run.generation == entry.run.generation && isActive(entry.run.state) &&
        entry.run.state != SkillState::Stopping && !entry.run.spared)
    {
        entry.run.cancel = Cancel::Safely;
    }
}

// -----------------------------------------------------------------------------
void SkillScheduler::cancelAll(SkillId p_id)
{
    Entry& entry = m_entries[p_id];
    for (std::uint32_t const generation : entry.queued)
    {
        keepEnd(p_id,
                { generation, SkillState::Cancelled, SkillReason::Cancelled });
    }
    entry.queued.clear();
    if (isActive(entry.run.state))
    {
        entry.run.cancel = std::max(entry.run.cancel, Cancel::Safely);
    }
}

// -----------------------------------------------------------------------------
void SkillScheduler::stopAll()
{
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        if (m_entries[id].spec.cancellable)
        {
            cancelAll(id);
        }
        else
        {
            m_entries[id].run.spared = true;
        }
    }
}

// -----------------------------------------------------------------------------
bool SkillScheduler::isStopping() const
{
    return std::ranges::any_of(
        m_entries, [](Entry const& p_entry) { return p_entry.isStopping(); });
}

// -----------------------------------------------------------------------------
std::vector<RunId> SkillScheduler::stopping() const
{
    std::vector<RunId> runs;
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        if (m_entries[id].isStopping())
        {
            runs.push_back({ id, m_entries[id].run.generation });
        }
    }
    return runs;
}

// -----------------------------------------------------------------------------
void SkillScheduler::cancelAll()
{
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        cancelAll(id);
        if (Cancel& cancel = m_entries[id].run.cancel; cancel != Cancel::None)
        {
            cancel = Cancel::AtOnce;
        }
    }
}

// -----------------------------------------------------------------------------
void SkillScheduler::reset()
{
    for (Entry& entry : m_entries)
    {
        entry.lease.release();
        // The request counter goes on: an old ticket never names a new run.
        entry.run = {};
        entry.queued.clear();
        entry.ended.clear();
    }
    // A limited trace keeps its memory.
    m_trace.assign(2U * m_trace_limit, SkillRun{});
    m_recorded = 0U;
    m_order = 0;
}

// -----------------------------------------------------------------------------
std::span<SkillRun const> SkillScheduler::trace() const
{
    if (m_trace_limit == 0U)
    {
        return m_trace;
    }
    // Each phase is written twice, one limit apart: the last ones always follow
    // each other in one of the two halves, or across the middle.
    bool const full = m_recorded > m_trace_limit;
    return { m_trace.data() + (full ? m_recorded % m_trace_limit : 0U),
             full ? m_trace_limit : m_recorded };
}

// -----------------------------------------------------------------------------
void SkillScheduler::limitTrace(std::size_t p_phases)
{
    std::span<SkillRun const> const known = trace();
    std::vector<SkillRun> const phases(known.begin(), known.end());
    std::size_t const first = m_recorded - phases.size();
    // At least a phase for each skill and as many to forget.
    m_trace_limit =
        p_phases == 0U ? 0U : std::max(p_phases, 2U * m_entries.size() + 2U);
    m_trace.assign(2U * m_trace_limit, SkillRun{});
    m_recorded = 0U;
    std::size_t extra = m_trace_limit != 0U && phases.size() > m_trace_limit
                            ? phases.size() - m_trace_limit
                            : 0U;
    for (std::size_t i = 0; i < phases.size(); ++i)
    {
        Run& owner = m_entries[phases[i].skill].run;
        bool const goes_on = isActive(owner.state) && owner.phase == first + i;
        if (extra > 0U && !goes_on)
        {
            --extra;
            continue;
        }
        std::size_t const phase = append(phases[i]);
        if (goes_on)
        {
            owner.phase = phase;
        }
    }
}

// -----------------------------------------------------------------------------
std::size_t SkillScheduler::append(SkillRun const& p_phase)
{
    if (m_trace_limit == 0U)
    {
        m_trace.push_back(p_phase);
        return m_recorded++;
    }
    // The oldest phase gives its place. One that goes on keeps it, and becomes
    // the newest: at most one turn for each skill that runs.
    while (m_recorded >= m_trace_limit)
    {
        std::size_t const oldest = m_recorded - m_trace_limit;
        Run& owner = m_entries[m_trace[oldest % m_trace_limit].skill].run;
        if (!isActive(owner.state) || owner.phase != oldest)
        {
            break;
        }
        owner.phase = m_recorded++;
    }
    std::size_t const place = m_recorded % m_trace_limit;
    m_trace[place] = p_phase;
    m_trace[place + m_trace_limit] = p_phase;
    return m_recorded++;
}

// -----------------------------------------------------------------------------
template <class Change>
void SkillScheduler::amend(std::size_t p_phase, Change const& p_change)
{
    if (m_trace_limit == 0U)
    {
        p_change(m_trace[p_phase]);
        return;
    }
    std::size_t const place = p_phase % m_trace_limit;
    p_change(m_trace[place]);
    p_change(m_trace[place + m_trace_limit]);
}

// -----------------------------------------------------------------------------
void SkillScheduler::record(SkillId p_id, Seconds p_now)
{
    Run& run = m_entries[p_id].run;
    // A run that stops says why at once, not only when it has ended.
    SkillReason const reason =
        run.state == SkillState::Stopping ? run.stop_reason : run.reason;
    // Keep the waiting interval on the timeline. The next phase starts here.
    bool waited = false;
    if (run.phase && run.state != SkillState::Waiting)
    {
        amend(*run.phase,
              [&waited, p_now](SkillRun& p_phase)
              {
                  waited = p_phase.state == SkillState::Waiting;
                  p_phase.end = p_now;
              });
    }
    if (!run.phase || waited)
    {
        run.phase.reset(); // Ended: this run begins another one.
        run.phase = append(
            { p_id, run.state, reason, run.blocker, run.other, p_now, p_now });
        return;
    }
    amend(*run.phase,
          [&](SkillRun& p_phase)
          {
              p_phase.state = run.state;
              p_phase.reason = reason;
              p_phase.blocker = run.blocker;
              p_phase.other = run.other;
              p_phase.end = p_now;
              if (run.reason == SkillReason::Failed)
              {
                  p_phase.failure = m_entries[p_id].skill->failure();
              }
          });
}

// -----------------------------------------------------------------------------
void SkillScheduler::finish(SkillId p_id,
                            SkillState p_state,
                            SkillReason p_reason,
                            Seconds p_now)
{
    Entry& entry = m_entries[p_id];
    Run& run = entry.run;
    entry.lease.release();
    run.cancel = Cancel::None;
    if (p_reason == SkillReason::Cancelled)
    {
        // What it waited for before does not say why it ended.
        run.blocker = NO_RESOURCE;
        run.other = NO_SKILL;
    }
    if (p_reason == SkillReason::Preempted && entry.spec.wait)
    {
        // The run is not over: it waits for its resources again, at its
        // place in the order, and starts again from Skill::reset.
        run.state = SkillState::Cancelled;
        run.reason = SkillReason::Preempted;
        record(p_id, p_now);
        run.state = SkillState::Waiting;
        run.phase.reset();
        record(p_id, p_now);
        changed(p_id, SkillState::Waiting);
        return;
    }
    run.state = p_state;
    run.reason = p_reason;
    keepEnd(p_id,
            { run.generation,
              p_state,
              p_reason,
              p_reason == SkillReason::Failed ? entry.skill->failure()
                                              : SkillFailure{} });
    record(p_id, p_now);
    changed(p_id, p_state);
    if (!entry.queued.empty())
    {
        std::uint32_t const next = entry.queued.front();
        entry.queued.erase(entry.queued.begin());
        enqueue(p_id, next);
    }
}

// -----------------------------------------------------------------------------
CellContext& SkillScheduler::contextOf(SkillId p_id) const
{
    if (m_entries[p_id].skill->drivesRobot())
    {
        return robotContextOf(p_id);
    }
    return *m_cell;
}

// -----------------------------------------------------------------------------
RobotContext& SkillScheduler::robotContextOf(SkillId p_id) const
{
    SkillSpec const& spec = m_entries[p_id].spec;
    if (spec.robot.empty())
    {
        // The only robot: with several, a skill names the one it drives.
        if (m_contexts.size() != 1U)
        {
            throw std::logic_error("Skill '" + spec.name +
                                   "' names no robot, and the cell has " +
                                   std::to_string(m_contexts.size()) +
                                   " robots: set SkillSpec::robot");
        }
        return m_contexts.front();
    }
    for (RobotContext& context : m_contexts)
    {
        if (context.robot.id() == spec.robot)
        {
            return context;
        }
    }
    throw std::runtime_error("Skill '" + spec.name + "' drives robot '" +
                             spec.robot + "', which is not in the world");
}

// -----------------------------------------------------------------------------
SkillBase::Contexts SkillScheduler::contextsOf(SkillId p_id) const
{
    return { *m_cell,
             m_entries[p_id].skill->drivesRobot() ? &robotContextOf(p_id)
                                                  : nullptr };
}

// -----------------------------------------------------------------------------
void SkillScheduler::stop(SkillId p_id,
                          SkillState p_state,
                          SkillReason p_reason,
                          bool p_at_once)
{
    Seconds const now = contextOf(p_id).time;
    Run& run = m_entries[p_id].run;
    if (run.state == SkillState::Stopping)
    {
        if (p_at_once)
        {
            finish(p_id, run.stop_state, run.stop_reason, now);
        }
        return;
    }
    if (run.state != SkillState::Running)
    {
        finish(p_id, p_state, p_reason, now);
        return;
    }
    {
        WriterScope const writer(m_entries[p_id].lease);
        m_entries[p_id].skill->runCancel(contextsOf(p_id));
    }
    if (p_at_once)
    {
        finish(p_id, p_state, p_reason, now);
        return;
    }
    // The resources stay held until the skill says the hardware is safe.
    run.state = SkillState::Stopping;
    run.stop_state = p_state;
    run.stop_reason = p_reason;
    run.stop_since = now;
    record(p_id, now);
    changed(p_id, SkillState::Stopping);
    stopping(p_id);
}

// -----------------------------------------------------------------------------
void SkillScheduler::stopping(SkillId p_id)
{
    Seconds const now = contextOf(p_id).time;
    Entry& entry = m_entries[p_id];
    Status status = Status::RUNNING;
    {
        WriterScope const writer(m_entries[p_id].lease);
        status = entry.skill->runStopping(contextsOf(p_id));
    }
    if (status == Status::RUNNING)
    {
        if (now - entry.run.stop_since < entry.spec.stop_timeout)
        {
            record(p_id, now);
            return;
        }
        if (entry.run.phase)
        {
            amend(*entry.run.phase,
                  [](SkillRun& p_phase) { p_phase.forced = true; });
        }
    }
    finish(p_id, entry.run.stop_state, entry.run.stop_reason, now);
}

// -----------------------------------------------------------------------------
bool SkillScheduler::victims(SkillId p_by, Victim& p_blocker)
{
    SkillSpec const& wanted = m_entries[p_by].spec;
    auto const isPreemptible = [&](SkillId p_victim)
    {
        if (p_victim >= m_entries.size() || p_victim == p_by)
        {
            return false;
        }
        Entry const& victim = m_entries[p_victim];
        // A stopping skill gives its resources back soon, whoever waits.
        return victim.run.state == SkillState::Stopping ||
               (victim.run.state == SkillState::Running &&
                (wanted.emergency || (victim.spec.cancellable &&
                                      victim.spec.priority < wanted.priority)));
    };
    // Adds a holder of the resource; false when it cannot be preempted.
    auto const add = [&](SkillId p_victim, ResourceId p_resource)
    {
        if (!isPreemptible(p_victim))
        {
            p_blocker = { p_victim < m_entries.size() ? p_victim : NO_SKILL,
                          p_resource };
            return false;
        }
        if (std::ranges::find(m_victims, p_victim, &Victim::skill) ==
            m_victims.end())
        {
            m_victims.push_back({ p_victim, p_resource });
        }
        return true;
    };
    // Adds every holder of the resource itself; false when one of them stays.
    auto const addHoldersOf = [&](ResourceId p_id, Access p_access)
    {
        if (m_resources.owner(p_id) != NO_OWNER)
        {
            return add(holder(p_id), p_id);
        }
        if (p_access == Access::Shared)
        {
            return true;
        }
        // Find shared reservations that block a request for sole access. A
        // reservation made outside the scheduler has no lease here, so the
        // scheduler cannot stop its owner.
        std::size_t found = 0U;
        for (SkillId user = 0; user < m_entries.size(); ++user)
        {
            auto const held = m_entries[user].lease.resources();
            if (std::ranges::find(held, p_id, &ResourceRequirement::id) !=
                held.end())
            {
                if (!add(user, p_id))
                {
                    return false;
                }
                ++found;
            }
        }
        p_blocker = { NO_SKILL, p_id };
        return found >= m_resources.countUsers(p_id);
    };

    // The same for the resource and those that share a part with it.
    auto const addHolders = [&](ResourceRequirement const& p_wanted)
    {
        return addHoldersOf(p_wanted.id, p_wanted.access) &&
               std::ranges::all_of(
                   m_resources.overlaps(p_wanted.id),
                   [&](ResourceId p_other)
                   { return addHoldersOf(p_other, p_wanted.access); });
    };

    // Phase 1 only: find every holder of every conflict, stop nobody.
    m_victims.clear();
    for (ResourceRequirement const& requirement : wanted.resources)
    {
        if (!addHolders(requirement))
        {
            return false;
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
void SkillScheduler::admit(SkillId p_id)
{
    Entry& entry = m_entries[p_id];
    SkillSpec const& spec = entry.spec;
    Run& run = entry.run;
    Seconds const now = contextOf(p_id).time;
    // A new run: the failure of the last one is no longer true.
    entry.skill->m_failure = {};

    // The run cannot start now: it waits, or fails when it may not wait.
    auto const block =
        [&](SkillReason p_reason, Victim const& p_blocker, bool p_wait)
    {
        run.blocker = p_blocker.resource;
        run.other = p_blocker.skill;
        if (p_wait)
        {
            run.reason = p_reason;
            record(p_id, now);
        }
        else
        {
            finish(p_id, SkillState::Failed, p_reason, now);
        }
    };

    // A broken gripper must not refuse the stop of the arm: an urgent skill
    // takes what failed too, already in its safe state.
    Faults const faults = spec.urgent ? Faults::Accept : Faults::Refuse;
    for (ResourceRequirement const& requirement : spec.resources)
    {
        if (!spec.urgent && !m_resources.isAvailable(requirement.id))
        {
            block(
                SkillReason::Unavailable, { NO_SKILL, requirement.id }, false);
            return;
        }
    }
    for (std::size_t i = 0; i < spec.preconditions.size(); ++i)
    {
        Precondition const& precondition = spec.preconditions[i];
        if (precondition.holds && !precondition.holds(robotContextOf(p_id)))
        {
            run.precondition = i;
            block(SkillReason::Precondition,
                  { NO_SKILL, NO_RESOURCE },
                  spec.wait);
            return;
        }
    }

    // Preemption is all or nothing: the victims are stopped only when every
    // holder of every conflict can be preempted.
    // An urgent skill (Stop) stops them at once; the others let them stop.
    if (m_resources.findConflict(spec.resources, faults))
    {
        Victim blocker{ NO_SKILL, NO_RESOURCE };
        if (!victims(p_id, blocker))
        {
            block(SkillReason::Busy, blocker, spec.wait);
            return;
        }
        for (Victim const& victim : m_victims)
        {
            Run& stopped = m_entries[victim.skill].run;
            if (stopped.state == SkillState::Running)
            {
                stopped.blocker = victim.resource;
                stopped.other = p_id;
            }
            stop(victim.skill,
                 SkillState::Cancelled,
                 SkillReason::Preempted,
                 spec.urgent);
        }
        if (m_resources.findConflict(spec.resources, faults))
        {
            // Some victims are still stopping: wait for them.
            block(SkillReason::Preempting, m_victims.front(), true);
            return;
        }
    }

    entry.lease = m_resources.acquire(spec.resources, faults);
    run.state = SkillState::Running;
    run.reason = SkillReason::None;
    run.blocker = NO_RESOURCE;
    run.other = NO_SKILL;
    {
        WriterScope const writer(m_entries[p_id].lease);
        entry.skill->reset();
    }
    record(p_id, now);
    changed(p_id, SkillState::Running);
}

// -----------------------------------------------------------------------------
void SkillScheduler::collect(SkillState p_state)
{
    m_queue.clear();
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        if (m_entries[id].run.state == p_state)
        {
            m_queue.push_back(id);
        }
    }
    std::ranges::sort(m_queue,
                      [this](SkillId p_a, SkillId p_b) noexcept
                      {
                          Entry const& a = m_entries[p_a];
                          Entry const& b = m_entries[p_b];
                          return a.spec.priority != b.spec.priority
                                     ? a.spec.priority > b.spec.priority
                                     : a.run.order < b.run.order;
                      });
}

// -----------------------------------------------------------------------------
void SkillScheduler::update(RobotContext& p_context)
{
    update(p_context, std::span<RobotContext>(&p_context, 1U));
}

// -----------------------------------------------------------------------------
void SkillScheduler::update(CellContext& p_cell,
                            std::span<RobotContext> p_contexts)
{
    m_cell = &p_cell;
    m_contexts = p_contexts;
    // Explicit cancellations.
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        m_entries[id].run.spared = false;
        Cancel const asked =
            std::exchange(m_entries[id].run.cancel, Cancel::None);
        if (asked != Cancel::None)
        {
            stop(id,
                 SkillState::Cancelled,
                 SkillReason::Cancelled,
                 asked == Cancel::AtOnce);
        }
    }

    // Stopping runs that were not stopped above: are they safe now?
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        Run const& run = m_entries[id].run;
        if (run.state == SkillState::Stopping &&
            run.stop_since < contextOf(id).time)
        {
            stopping(id);
        }
    }

    // Runs whose resources failed, stopping or not.
    for (SkillId id = 0; id < m_entries.size(); ++id)
    {
        Entry& entry = m_entries[id];
        if ((entry.run.state != SkillState::Running &&
             entry.run.state != SkillState::Stopping) ||
            entry.spec.urgent)
        {
            continue; // Not a run, or a stop: it holds what still works.
        }
        for (ResourceRequirement const& requirement : entry.spec.resources)
        {
            if (!m_resources.isAvailable(requirement.id))
            {
                // The resource is gone: no stopping phase can use it.
                entry.run.blocker = requirement.id;
                entry.run.other = NO_SKILL;
                stop(id, SkillState::Failed, SkillReason::ResourceLost, true);
                break;
            }
        }
    }

    // Admission by priority, then by request order. An admission may change
    // the state of the skills that follow (a preemption).
    collect(SkillState::Waiting);
    for (SkillId const id : m_queue)
    {
        if (state(id) == SkillState::Waiting)
        {
            admit(id);
        }
    }

    // Tick the runs, highest priority first.
    collect(SkillState::Running);
    for (SkillId const id : m_queue)
    {
        if (state(id) != SkillState::Running)
        {
            continue;
        }
        Seconds const now = contextOf(id).time;
        Status status = Status::RUNNING;
        {
            // The skill can command only the devices it has reserved.
            WriterScope const writer(m_entries[id].lease);
            status = m_entries[id].skill->runTick(contextsOf(id));
        }
        if (status == Status::SUCCESS)
        {
            finish(id, SkillState::Succeeded, SkillReason::None, now);
        }
        else if (status == Status::FAILURE)
        {
            // It says that it cannot go on, not that the hardware is still: it
            // stops as a cancelled run, a base that drives must slow down.
            stop(id, SkillState::Failed, SkillReason::Failed, false);
        }
        else
        {
            record(id, now);
        }
    }
}

} // namespace robotik
