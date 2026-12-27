// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Backchaining.hpp"
#include "RobotIK/Autonomy/Planning/PlanGraph.hpp"
#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"
#include "RobotIK/Autonomy/Planning/TreeText.hpp"
#include "RobotIK/Common/Text.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <chrono>
#include <set>
#include <sstream>
#include <stdexcept>

//! Plans dropped in a row because the beliefs changed during the search; then
//! the robot waits before it tries again, and counts a replan.
static constexpr unsigned MAX_STALE_PLANS = 3U;

namespace robotik
{

// -----------------------------------------------------------------------------
char const* toString(PlanState p_state)
{
    switch (p_state)
    {
        case PlanState::Idle:
            return "idle";
        case PlanState::Planning:
            return "planning";
        case PlanState::Waiting:
            return "waiting";
        case PlanState::Executing:
            return "executing";
        case PlanState::Succeeded:
            return "succeeded";
        case PlanState::Failed:
            return "failed";
    }
    return "?";
}

// -----------------------------------------------------------------------------
char const* toString(PlanFailure p_failure)
{
    switch (p_failure)
    {
        case PlanFailure::None:
            return "none";
        case PlanFailure::NoPlan:
            return "no plan";
        case PlanFailure::GaveUp:
            return "gave up";
        case PlanFailure::BadSetup:
            return "bad setup";
        case PlanFailure::Step:
            return "step failed";
        case PlanFailure::Unstable:
            return "unstable world";
    }
    return "?";
}

// -----------------------------------------------------------------------------
char const* toString(StepStatus p_status)
{
    switch (p_status)
    {
        case StepStatus::Pending:
            return "pending";
        case StepStatus::Skipped:
            return "skipped";
        case StepStatus::Done:
            return "done";
        case StepStatus::Failed:
            return "failed";
    }
    return "?";
}

// -----------------------------------------------------------------------------
PlanExecutor::PlanExecutor(PlannerSpec p_spec,
                           Knowledge const& p_knowledge,
                           PlanningDomain const& p_domain,
                           bt::NodeFactory& p_factory,
                           SkillScheduler& p_skills,
                           std::shared_ptr<PlanningEngine> p_engine)
    : m_spec(std::move(p_spec)),
      m_knowledge(p_knowledge),
      m_factory(p_factory),
      m_skills(p_skills),
      m_engine(p_engine ? std::move(p_engine) : makeKairosPlanner())
{
    if (std::string const why =
            m_engine->load(m_knowledge.getText(), m_knowledge.getFile());
        !why.empty())
    {
        throw std::runtime_error("PDDL domain rejected by the planner:\n" +
                                 why);
    }
    bindActions(p_domain);
    m_typed = m_knowledge.getSchema().constants;
    for (PlanningObject const& object : m_knowledge.getObjects())
    {
        m_typed[object.name] = object.type;
    }
    m_static = staticPredicates(m_knowledge.getSchema());
}

// -----------------------------------------------------------------------------
PlanExecutor::~PlanExecutor()
{
    cancel();
}

// -----------------------------------------------------------------------------
//! The name of an action or of a skill without what PDDL and C++ write
//! differently: @c pick_up and @c PickUp are the same.
static std::string plainName(std::string_view p_name)
{
    std::string name = lowerCase(p_name);
    std::erase_if(name,
                  [](char p_c) noexcept { return p_c == '_' || p_c == '-'; });
    return name;
}

// -----------------------------------------------------------------------------
//! The skill of the same name as an action, with the same number of
//! arguments: "PickUp({0}, {1})", or an empty text.
static std::string skillOf(std::string const& p_action,
                           std::size_t p_arity,
                           SkillScheduler const& p_skills)
{
    std::vector<std::string> names;
    for (SkillSpec const& skill : p_skills.getTemplates())
    {
        names.push_back(skill.name);
    }
    for (SkillId id = 0U; id < p_skills.size(); ++id)
    {
        names.push_back(p_skills.name(id));
    }
    for (std::string const& name : names)
    {
        SkillCall const call = parseSkillCall(name);
        if (call.args.size() != p_arity ||
            plainName(call.name) != plainName(p_action))
        {
            continue;
        }
        std::string node = call.name;
        for (std::size_t i = 0U; i < p_arity; ++i)
        {
            node += (i == 0U ? "({" : ", {") + std::to_string(i) + "}";
        }
        return node + (p_arity == 0U ? "" : ")");
    }
    return {};
}

// -----------------------------------------------------------------------------
void PlanExecutor::bindActions(PlanningDomain const& p_domain)
{
    std::string errors;
    auto const& actions = m_knowledge.getSchema().actions;
    for (auto const& [name, binding] : p_domain.bindings())
    {
        if (!actions.contains(name))
        {
            errors +=
                "\n  - binding '" + name + "' is not an action of the domain";
        }
    }
    for (auto const& [name, action] : actions)
    {
        std::vector<std::string> const args(action.parameters.size(), "x");
        ActionBinding const* const given = p_domain.binding(name);
        std::string const skill =
            given != nullptr ? "" : skillOf(name, args.size(), m_skills);
        if (given == nullptr && skill.empty())
        {
            errors += "\n  - action '" + name +
                      "' has no skill of its name with " +
                      std::to_string(args.size()) +
                      " argument(s) and no binding (PlanningDomain::bind in "
                      "the scenario logic)";
            continue;
        }
        ActionBinding const binding =
            given != nullptr ? *given : ActionBinding{ { skill }, {} };
        try
        {
            for (std::string const& node : binding.nodes)
            {
                (void)expand(node, args);
            }
            for (auto const& [key, value] : binding.parameters)
            {
                (void)expand(value, args);
            }
        }
        catch (std::out_of_range const& error)
        {
            errors += "\n  - binding of '" + name + "': " + error.what();
        }
        m_bindings[name] = binding;
    }
    if (!errors.empty())
    {
        throw std::runtime_error("the planner cannot run every action:" +
                                 errors);
    }
}

// -----------------------------------------------------------------------------
Result<void> PlanExecutor::check(Goal const& p_goal) const
{
    if (isEmpty(p_goal))
    {
        return robotik::failure("no goal");
    }
    if (m_spec.method == PlannerMethod::Backchaining && p_goal.literals.empty())
    {
        return robotik::failure(
            "planner.method pabt grows its tree from a goal list: "
            "goal_pddl is for the search only");
    }
    std::vector<std::string> errors;
    for (Literal const& literal : p_goal.literals)
    {
        if (Result<void> const fits = m_knowledge.check(literal); !fits)
        {
            errors.push_back(toString(literal) + ": " + fits.error());
        }
        else if (std::ranges::any_of(literal.atom.args,
                                     [](std::string const& p_arg)
                                     { return p_arg.starts_with('?'); }))
        {
            errors.push_back(toString(literal) +
                             ": name the objects, not a variable");
        }
    }
    return errors.empty() ? success() : robotik::failure(joined(errors, "; "));
}

// -----------------------------------------------------------------------------
Result<void> PlanExecutor::start(Goal p_goal, Seed p_seed)
{
    ROBOTIK_TRY(check(p_goal));
    cancel();
    m_goal = std::move(p_goal);
    for (Literal& literal : m_goal.literals)
    {
        // PDDL does not tell case apart: a goal may name an entity by its id.
        std::ranges::transform(
            literal.atom.args, literal.atom.args.begin(), lowerCase);
    }
    m_seed = p_seed.value;
    m_state = PlanState::Planning;
    m_stale = 0U;
    m_cause = PlanFailure::None;
    m_replans = 0U;
    m_failure.clear();
    m_history.clear();
    m_plan.clear();
    m_done = 0U;
    m_steps.clear();
    m_order.clear();
    m_started.clear();
    m_backchain = {};
    return success();
}

// -----------------------------------------------------------------------------
void PlanExecutor::cancel()
{
    if (m_tree)
    {
        // Each node cancels the run it asked for: the skills of the other
        // branches of the mission go on.
        m_tree->halt();
        m_tree.reset();
    }
    if (m_request || m_probe)
    {
        m_engine->cancel();
        m_request.reset();
        m_probe.reset();
    }
    m_state =
        m_state == PlanState::Idle ? PlanState::Idle : PlanState::Planning;
}

// -----------------------------------------------------------------------------
void PlanExecutor::stop()
{
    cancel();
    m_state = PlanState::Idle;
}

// -----------------------------------------------------------------------------
void PlanExecutor::replan(std::string p_cause)
{
    cancel();
    m_failure = std::move(p_cause);
}

// -----------------------------------------------------------------------------
TreeClock PlanExecutor::treeClock() const
{
    return [this]
    {
        std::chrono::duration<double> const elapsed(m_now.value());
        return std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                elapsed));
    };
}

// -----------------------------------------------------------------------------
Status PlanExecutor::tick(CellContext const& p_context)
{
    m_context = &p_context;
    m_now = p_context.time;
    bool const reactive = m_spec.method == PlannerMethod::Backchaining;
    if (m_state == PlanState::Waiting && p_context.time >= m_resume)
    {
        m_state = PlanState::Planning;
    }
    if (m_state == PlanState::Planning)
    {
        std::string cause =
            m_history.empty() ? std::string("start") : m_failure;
        if (reactive)
        {
            if (m_backchain.conditions.empty())
            {
                m_backchain = backchainTree(m_goal.literals);
            }
            compileBackchain(std::move(cause));
        }
        else
        {
            plan(std::move(cause));
        }
    }
    if (m_state == PlanState::Executing)
    {
        m_check_failure.clear();
        m_failed.clear();
        bt::Status const status = m_tree->tick();
        if (status == bt::Status::SUCCESS)
        {
            std::string missing = missingGoal();
            if (missing.empty())
            {
                m_state = PlanState::Succeeded;
            }
            else
            {
                retry(std::move(missing));
            }
        }
        else if (status == bt::Status::FAILURE)
        {
            std::string cause =
                m_check_failure.empty() ? stepFailure() : m_check_failure;
            std::size_t const failed = failingStep();
            if (failed < m_steps.size())
            {
                m_steps[failed] = StepStatus::Failed;
            }
            // The steps still running stop; the skills asked by others go on.
            m_tree->halt();
            // PA-BT: a condition no action was put under yet grows the tree.
            // Else an action failed: try again later.
            if (reactive && grow())
            {
                compileBackchain(m_failure);
            }
            else
            {
                bool const stuck =
                    reactive && failed >= m_steps.size() && !m_failure.empty();
                retry(stuck ? m_failure : std::move(cause));
            }
        }
    }
    m_context = nullptr;
    switch (m_state)
    {
        case PlanState::Idle:
            return Status::IDLE;
        case PlanState::Succeeded:
            return Status::SUCCESS;
        case PlanState::Failed:
            return Status::FAILURE;
        case PlanState::Planning:
        case PlanState::Waiting:
        case PlanState::Executing:
            break;
    }
    return Status::RUNNING;
}

// -----------------------------------------------------------------------------
bt::Tree const* PlanExecutor::tree() const
{
    return m_tree.get();
}

// -----------------------------------------------------------------------------
void PlanExecutor::plan(std::string p_cause)
{
    if (!isThreaded())
    {
        PlanningRecord record = request(*m_context, std::move(p_cause));
        record.result = m_engine->solve(record.problem, getOptions());
        accept(std::move(record));
        return;
    }
    if (!m_request)
    {
        m_request = request(*m_context, std::move(p_cause));
        m_engine->submit(m_request->problem, getOptions());
        return;
    }
    if (!isDue(*m_request, *m_context))
    {
        return;
    }
    PlanningRecord record = std::move(*m_request);
    m_request.reset();
    record.result = m_engine->take();
    // The robot went on during the search. A plan that still works from the
    // beliefs of now is good, whatever else changed; any other answer is
    // about a world that is gone.
    PlanningRecord current = request(*m_context, record.cause);
    if (current.problem == record.problem ||
        (solved(record.result) &&
         m_engine->isValid(current.problem, record.result.steps)))
    {
        m_stale = 0U;
        current.result = std::move(record.result);
        accept(std::move(current));
        return;
    }
    if (++m_stale < MAX_STALE_PLANS)
    {
        current.cause = "the beliefs changed during the search";
        m_request = std::move(current);
        m_engine->submit(m_request->problem, getOptions());
        return;
    }
    m_stale = 0U;
    retry("the beliefs change faster than the search", PlanFailure::Unstable);
}

// -----------------------------------------------------------------------------
void PlanExecutor::probe(CellContext const& p_supposed)
{
    m_probe = request(p_supposed, "would an answer help?");
    if (isThreaded())
    {
        m_engine->submit(m_probe->problem, getOptions());
    }
    else
    {
        m_probe->result = m_engine->solve(m_probe->problem, getOptions());
    }
}

// -----------------------------------------------------------------------------
std::optional<bool> PlanExecutor::getProbe(CellContext const& p_context)
{
    if (!m_probe || (isThreaded() && !isDue(*m_probe, p_context)))
    {
        return std::nullopt;
    }
    bool const helps =
        solved(isThreaded() ? m_engine->take() : m_probe->result);
    m_probe.reset();
    return helps;
}

// -----------------------------------------------------------------------------
PlanningOptions PlanExecutor::getOptions() const
{
    PlanningOptions options;
    options.search = m_spec.search;
    options.seed = m_seed;
    options.timeout = std::chrono::milliseconds(static_cast<std::int64_t>(
        std::max(0.001, m_spec.timeout.value()) * 1000.0));
    return options;
}

// -----------------------------------------------------------------------------
PlanningRecord PlanExecutor::request(CellContext const& p_context,
                                     std::string p_cause) const
{
    PlanningRecord record;
    record.time = p_context.time;
    record.cause = std::move(p_cause);
    record.observed = m_knowledge.observe(p_context);
    record.problem = problemOf(record.observed, p_context.beliefs);
    return record;
}

// -----------------------------------------------------------------------------
bool PlanExecutor::isDue(PlanningRecord const& p_request,
                         CellContext const& p_context) const
{
    // The latency decides in a simulation: a search that lasts longer is
    // waited for, so that a slow computer gives the same run. Half a tick
    // of margin: the sum of the steps may round below it.
    return p_context.time - p_request.time + p_context.dt * 0.5 >=
               m_spec.latency &&
           (!m_spec.background || m_engine->isReady());
}

// -----------------------------------------------------------------------------
//! What a person must know of a search without plan.
static std::string describeFailure(PlanningResult const& p_result)
{
    std::string why = std::string("planner: ") + toString(p_result.status);
    std::string const line =
        p_result.diagnostics.substr(0U, p_result.diagnostics.find('\n'));
    why += line.empty() ? "" : " (" + line + ")";
    if (p_result.status == PlanningResult::Status::TimedOut)
    {
        // The only wall clock of a run: say it, a CI must not trust it.
        why += " after " +
               std::to_string(
                   static_cast<long>(p_result.elapsed.value() * 1000.0)) +
               " ms; the result depends on the machine";
    }
    return why;
}

// -----------------------------------------------------------------------------
void PlanExecutor::accept(PlanningRecord p_record)
{
    m_plan.clear();
    m_done = 0U;
    m_tree.reset();
    m_history.push_back(std::move(p_record));
    PlanningResult const& result = m_history.back().result;
    using Answer = PlanningResult::Status;
    if (!solved(result))
    {
        m_steps.clear();
        if (result.status == Answer::Invalid)
        {
            // A wrong problem will not get better by waiting.
            fail(describeFailure(result), PlanFailure::BadSetup);
            return;
        }
        bool const none = result.status == Answer::Unsolvable ||
                          result.status == Answer::NoPlanFound;
        retry(describeFailure(result),
              none ? PlanFailure::NoPlan : PlanFailure::GaveUp);
        return;
    }
    for (GroundAction const& step : result.steps)
    {
        m_plan.push_back({ step.name,
                           m_knowledge.ids(step.args),
                           step.start,
                           step.duration });
    }
    m_steps.assign(m_plan.size(), StepStatus::Pending);
    if (!m_plan.empty())
    {
        compile();
        return;
    }
    // Nothing to do: the goal holds in the problem. It must also hold in the
    // beliefs (the same check as at the end of a plan).
    if (std::string missing = missingGoal(); missing.empty())
    {
        m_state = PlanState::Succeeded;
    }
    else
    {
        retry(std::move(missing));
    }
}

// -----------------------------------------------------------------------------
std::string PlanExecutor::title(std::size_t p_step) const
{
    return std::to_string(p_step + 1U) + ". " + toPddl(m_plan[p_step]);
}

// -----------------------------------------------------------------------------
//! "1" for the end of step 1, "start of 1" for its start.
static std::string toText(std::vector<PlanEvent> const& p_events)
{
    return joined(p_events,
                  ", ",
                  [](PlanEvent const& p_event)
                  {
                      return (p_event.end ? "" : "start of ") +
                             std::to_string(p_event.step + 1U);
                  });
}

// -----------------------------------------------------------------------------
void PlanExecutor::compile()
{
    m_order = partialOrder();
    m_started.assign(m_plan.size(), false);
    m_start_times.assign(m_plan.size(), Seconds(0.0));
    TreeText text(m_factory);
    auto const call = [&](std::size_t p_step)
    {
        text.call(title(p_step),
                  "step_" + std::to_string(p_step),
                  parameters(m_plan[p_step]));
    };
    text.tree(
        "BehaviorTree",
        [&]
        {
            if (sequential(m_order))
            {
                text.node("Sequence",
                          "Plan",
                          [&]
                          {
                              for (std::size_t k = 0U; k < m_plan.size(); ++k)
                              {
                                  call(k);
                              }
                          });
                return;
            }
            // Every step at once; each waits for its predecessors, runs once,
            // and the first failure fails the plan.
            auto const step = [&](std::size_t k)
            {
                std::vector<PlanEvent> const& events = m_order[k].start_after;
                text.leaf((events.empty() ? "Start "
                                          : "After " + toText(events) + ": ") +
                              title(k),
                          [this, k] { return ready(k); });
                call(k);
            };
            text.node("Parallel",
                      "Plan",
                      [&]
                      {
                          for (std::size_t k = 0U; k < m_plan.size(); ++k)
                          {
                              text.node(
                                  "RunOnce",
                                  "",
                                  [&]
                                  {
                                      text.node("Sequence",
                                                title(k),
                                                [&] { step(k); });
                                  },
                                  {},
                                  "child");
                          }
                      },
                      { "success_on_all: true", "fail_on_all: false" });
        });
    auto const work = [&](std::size_t k)
    {
        // The world may have changed since the plan, or since the step
        // before: what the action needs is read again.
        text.leaf("May start? " + title(k), [this, k] { return mayStart(k); });
        for (std::string const& node : nodes(m_plan[k]))
        {
            text.action(node);
        }
        // A step of a temporal plan may have to last until others end (a
        // tray held while the other arm works).
        if (std::vector<PlanEvent> const& events = m_order[k].end_after;
            !events.empty())
        {
            text.leaf("Until " + toText(events) + ": " + title(k),
                      [this, k] { return mayEnd(k); });
        }
        text.leaf("Check " + title(k), [this, k] { return verify(k); });
    };
    text.subtrees(
        [&]
        {
            for (std::size_t k = 0U; k < m_plan.size(); ++k)
            {
                // A step whose effects already hold is skipped: the beliefs
                // may have changed since the plan (an object seen on the way).
                auto const step = [&]
                {
                    text.leaf("Done already? " + title(k),
                              [this, k] { return skip(k); });
                    text.node("Sequence", "Do", [&] { work(k); });
                };
                text.tree("step_" + std::to_string(k),
                          [&] { text.node("Selector", title(k), step); });
            }
        });
    build(text.get());
}

// -----------------------------------------------------------------------------
void PlanExecutor::build(std::string const& p_text)
{
    m_history.back().tree = p_text;
    for (GroundAction const& step : m_plan)
    {
        (void)registerSkills(m_factory, m_skills, nodes(step));
    }
    m_blackboard = std::make_shared<bt::Blackboard>();
    auto built = bt::Builder::fromText(m_factory, p_text, m_blackboard);
    if (!built)
    {
        m_tree.reset();
        fail("behavior tree of the plan: " + built.getError() +
                 " (a binding names a node that is not a skill?)",
             PlanFailure::BadSetup);
        return;
    }
    m_tree = std::move(built.getValue());
    m_tree->clock(treeClock());
    m_state = PlanState::Executing;
}

// -----------------------------------------------------------------------------
std::vector<std::string> PlanExecutor::nodes(GroundAction const& p_step) const
{
    std::vector<std::string> result;
    if (auto const found = m_bindings.find(p_step.name);
        found != m_bindings.end())
    {
        for (std::string const& node : found->second.nodes)
        {
            result.push_back(expand(node, p_step.args));
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
std::vector<std::pair<std::string, std::string>>
PlanExecutor::parameters(GroundAction const& p_step) const
{
    std::vector<std::pair<std::string, std::string>> result;
    if (auto const found = m_bindings.find(p_step.name);
        found != m_bindings.end())
    {
        result = found->second.parameters;
        for (auto& [key, value] : result)
        {
            value = expand(value, p_step.args);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
//! These literals of an action, with the arguments of a step (PDDL names).
static std::vector<Literal> ground(GroundAction const& p_step,
                                   ActionSchema const& p_action,
                                   std::vector<Literal> p_literals)
{
    for (Literal& literal : p_literals)
    {
        for (std::string& arg : literal.atom.args)
        {
            std::size_t const count =
                std::min(p_step.args.size(), p_action.parameters.size());
            for (std::size_t i = 0U; i < count; ++i)
            {
                if (arg == "?" + p_action.parameters[i].name)
                {
                    arg = lowerCase(p_step.args[i]);
                    break;
                }
            }
        }
    }
    return p_literals;
}

// -----------------------------------------------------------------------------
std::vector<Literal> PlanExecutor::effects(std::size_t p_step,
                                           bool& p_partial) const
{
    GroundAction const& step = m_plan[p_step];
    auto const& actions = m_knowledge.getSchema().actions;
    auto const action = actions.find(step.name);
    p_partial = action == actions.end() || action->second.partial;
    return action == actions.end()
               ? std::vector<Literal>{}
               : ground(step, action->second, action->second.effects);
}

// -----------------------------------------------------------------------------
Truth PlanExecutor::now(Literal const& p_literal) const
{
    return m_knowledge.evaluate(p_literal, *m_context);
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::mayStart(std::size_t p_step)
{
    GroundAction const& step = m_plan[p_step];
    auto const& actions = m_knowledge.getSchema().actions;
    auto const action = actions.find(step.name);
    // An "over all" condition of a durative action may become true by the
    // start of the action itself: only plain actions are checked.
    if (!m_spec.verify || action == actions.end() || action->second.durative)
    {
        return bt::Status::SUCCESS;
    }
    for (Literal const& condition :
         ground(step, action->second, action->second.preconditions))
    {
        if (now(condition) == Truth::False)
        {
            m_check_failure = title(p_step) + ": not started, " +
                              toString(condition) + " no longer holds";
            return bt::Status::FAILURE;
        }
    }
    return bt::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::verify(std::size_t p_step)
{
    bool partial = false;
    for (Literal const& effect :
         m_spec.verify ? effects(p_step, partial) : std::vector<Literal>{})
    {
        bool const seen =
            !m_spec.observed || seenSince(effect, m_start_times[p_step]);
        if (seen && now(effect) != Truth::False)
        {
            continue;
        }
        m_check_failure = title(p_step) + ": " + toString(effect) +
                          " expected, " +
                          (seen ? std::string("the beliefs say ") +
                                      toString(now({ effect.atom }))
                                : "not observed since the step started");
        return bt::Status::FAILURE;
    }
    finish(p_step, StepStatus::Done);
    return bt::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::skip(std::size_t p_step)
{
    bool partial = true;
    std::vector<Literal> const expected = effects(p_step, partial);
    // Every effect must be known to hold: unknown is not enough to skip.
    if (partial || expected.empty() ||
        !std::ranges::all_of(expected,
                             [this](Literal const& p_effect)
                             { return now(p_effect) == Truth::True; }))
    {
        return bt::Status::FAILURE;
    }
    finish(p_step, StepStatus::Skipped);
    return bt::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
bool PlanExecutor::reached(PlanEvent const& p_event) const
{
    StepStatus const status = m_steps[p_event.step];
    bool const over =
        status == StepStatus::Done || status == StepStatus::Skipped;
    return over || (!p_event.end && m_started[p_event.step]);
}

// -----------------------------------------------------------------------------
bool PlanExecutor::allReached(std::vector<PlanEvent> const& p_events) const
{
    return std::ranges::all_of(p_events,
                               [this](PlanEvent const& p_event)
                               { return reached(p_event); });
}

// -----------------------------------------------------------------------------
bool PlanExecutor::running(std::size_t p_step) const
{
    if (m_state != PlanState::Executing || p_step >= m_steps.size())
    {
        return false;
    }
    return m_spec.method == PlannerMethod::Backchaining
               ? acting(p_step)
               : m_steps[p_step] == StepStatus::Pending &&
                     allReached(m_order[p_step].start_after);
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::ready(std::size_t p_step)
{
    if (!allReached(m_order[p_step].start_after))
    {
        return bt::Status::RUNNING;
    }
    m_started[p_step] = true;
    m_start_times[p_step] = m_now;
    return bt::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
bt::Status PlanExecutor::mayEnd(std::size_t p_step) const
{
    return allReached(m_order[p_step].end_after) ? bt::Status::SUCCESS
                                                 : bt::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void PlanExecutor::finish(std::size_t p_step, StepStatus p_status)
{
    m_steps[p_step] = p_status;
    m_done = static_cast<std::size_t>(std::ranges::count_if(
        m_steps,
        [](StepStatus p_s) noexcept
        { return p_s == StepStatus::Done || p_s == StepStatus::Skipped; }));
}

// -----------------------------------------------------------------------------
//! True for a run that ended without success.
static bool hasFailed(SkillState p_state)
{
    return p_state == SkillState::Failed || p_state == SkillState::Cancelled;
}

// -----------------------------------------------------------------------------
std::size_t PlanExecutor::failingStep() const
{
    std::size_t first = m_plan.size();
    for (std::size_t k = 0U; k < m_plan.size(); ++k)
    {
        if (m_steps[k] != StepStatus::Pending)
        {
            continue;
        }
        for (std::string const& node : nodes(m_plan[k]))
        {
            SkillId const id = m_skills.find(node);
            if (id != NO_SKILL && hasFailed(m_skills.state(id)))
            {
                return k;
            }
        }
        // A tree grown from the goal has no order: only a failed skill tells
        // the step.
        if (first == m_plan.size() &&
            m_spec.method != PlannerMethod::Backchaining &&
            allReached(m_order[k].start_after))
        {
            first = k;
        }
    }
    return first;
}

// -----------------------------------------------------------------------------
std::vector<StepOrder> PlanExecutor::partialOrder() const
{
    std::vector<StepOrder> chain(m_plan.size());
    for (std::size_t k = 1U; k < m_plan.size(); ++k)
    {
        chain[k].start_after = { { k - 1U, true } };
    }
    if (!m_spec.parallel)
    {
        return chain;
    }
    std::vector<StepFootprint> prints;
    for (GroundAction const& step : m_plan)
    {
        auto const& actions = m_knowledge.getSchema().actions;
        auto const action = actions.find(step.name);
        if (action == actions.end())
        {
            return chain; // Unknown to RobotIK: keep the plan as it is.
        }
        StepFootprint print = footprint(action->second, step);
        for (std::string const& node : nodes(step))
        {
            if (SkillId const id = m_skills.obtain(node); id != NO_SKILL)
            {
                std::vector<ResourceRequirement> const& needed =
                    m_skills.description(id).resources;
                print.resources.insert(
                    print.resources.end(), needed.begin(), needed.end());
            }
        }
        prints.push_back(std::move(print));
    }
    return orderSteps(prints);
}

// -----------------------------------------------------------------------------
bool PlanExecutor::seenSince(Literal const& p_literal, Seconds p_since) const
{
    if (now(p_literal) == Truth::Unknown)
    {
        return false; // the beliefs cannot tell
    }
    // Every object of the literal the robot has beliefs about must have been
    // observed again since the step started.
    for (std::string const& id : m_knowledge.ids(p_literal.atom.args))
    {
        WorldObject const* belief = m_context->beliefs.find(id);
        if (belief != nullptr && belief->seen < p_since)
        {
            return false;
        }
    }
    return true;
}

// -----------------------------------------------------------------------------
std::string PlanExecutor::missingGoal() const
{
    for (Literal const& goal : m_goal.literals)
    {
        // verify: observed is strict: a goal the beliefs cannot tell is
        // not confirmed, so not reached.
        Truth const value = now(goal);
        if (value == Truth::False ||
            (value == Truth::Unknown && m_spec.observed))
        {
            return "plan done but goal " + toString(goal) +
                   (value == Truth::False ? " not reached"
                                          : " not confirmed by the beliefs");
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
std::string PlanExecutor::stepFailure() const
{
    std::size_t const failed = failingStep();
    if (failed >= m_plan.size())
    {
        return "the plan failed";
    }
    for (std::string const& node : nodes(m_plan[failed]))
    {
        SkillId const id = m_skills.find(node);
        if (id == NO_SKILL || !hasFailed(m_skills.state(id)))
        {
            continue;
        }
        SkillReason const reason = m_skills.reason(id);
        std::string text = title(failed) + ": skill " + node + " ";
        if (reason == SkillReason::Failed)
        {
            std::string const& why = m_skills.skill(id).failure().why;
            return text + (why.empty() ? "failed (it gave no reason)"
                                       : "failed: " + why);
        }
        text +=
            toString(m_skills.state(id)) + std::string(" (") + toString(reason);
        if (ResourceId const blocker = m_skills.blocker(id);
            blocker != NO_RESOURCE)
        {
            text += ": " + m_skills.getResources().getName(blocker);
        }
        return text + ")";
    }
    return title(failed) + " failed";
}

// -----------------------------------------------------------------------------
void PlanExecutor::fail(std::string p_why, PlanFailure p_failure)
{
    m_cause = p_failure;
    m_failure = std::move(p_why);
    m_state = PlanState::Failed;
}

// -----------------------------------------------------------------------------
void PlanExecutor::retry(std::string p_cause, PlanFailure p_failure)
{
    if (m_replans >= m_spec.max_replans)
    {
        fail(p_cause + " (no replan left)", p_failure);
        return;
    }
    ++m_replans;
    m_failure = std::move(p_cause);
    m_resume = m_now + m_spec.replan_delay;
    m_state = PlanState::Waiting;
}

// -----------------------------------------------------------------------------
std::string PlanExecutor::problem(CellContext const& p_context) const
{
    return problemOf(m_knowledge.observe(p_context), p_context.beliefs);
}

// -----------------------------------------------------------------------------
std::string PlanExecutor::problemOf(std::vector<ObservedAtom> const& p_observed,
                                    Beliefs const& p_beliefs) const
{
    std::string const& domain = m_knowledge.getSchema().name;
    std::ostringstream text;
    text << "; Generated by RobotIK from the world, the scenario and the "
            "beliefs.\n"
         << "(define (problem now)\n  (:domain " << domain << ")\n";
    if (!m_knowledge.getObjects().empty())
    {
        text << "  (:objects\n";
        for (PlanningObject const& object : m_knowledge.getObjects())
        {
            text << "    " << object.name << " - " << object.type << "\n";
        }
        text << "  )\n";
    }
    text << "  (:init\n";
    std::set<Atom> written;
    auto const write = [&](Atom const& p_atom)
    {
        if (written.insert(p_atom).second)
        {
            text << "    " << toPddl(p_atom) << "\n";
        }
    };
    std::vector<Atom> const known = m_knowledge.getFacts(p_beliefs);
    text << (known.empty()
                 ? ""
                 : "    ; facts of the scenario, and told by persons\n");
    std::ranges::for_each(known, write);
    text << "    ; observed on the beliefs\n";
    for (auto const& [atom, value] : p_observed)
    {
        if (value == Truth::True)
        {
            write(atom);
        }
    }
    text << "  )\n";
    if (!m_goal.pddl.empty())
    {
        text << "  (:goal " << m_goal.pddl << ")\n";
    }
    else
    {
        text << "  (:goal (and\n";
        for (Literal const& goal : m_goal.literals)
        {
            text << "    " << toPddl(goal) << "\n";
        }
        text << "  ))\n";
    }
    text << ")\n";
    return text.str();
}

} // namespace robotik
