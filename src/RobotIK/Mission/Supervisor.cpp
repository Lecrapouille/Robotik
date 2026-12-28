// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Supervisor.hpp"

#include "MethodRunner.hpp"

#include "RobotIK/Autonomy/Planning/Resolution.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Common/Text.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! What a person calls a recipe: the name of its file.
static std::string nameOf(Recipe const& p_recipe)
{
    return (p_recipe.grafcet ? p_recipe.grafcet->file : p_recipe.behavior_tree)
        .filename()
        .string();
}

// -----------------------------------------------------------------------------
Supervisor::Supervisor(Mission& p_mission, MethodRunner& p_runner)
    : m_mission(p_mission),
      m_runner(p_runner),
      m_role(p_mission.getSpec().role),
      m_agenda(m_role)
{
}

// -----------------------------------------------------------------------------
void Supervisor::prepare()
{
    m_keep = checkRole(m_role, m_mission.planning(), m_runner);
    m_agenda = Agenda(m_role);
    m_kept.assign(m_keep.size(), {});
    m_inquiry.emplace(m_mission.planning(), *m_runner.getPlanner());
}

// -----------------------------------------------------------------------------
void Supervisor::reset()
{
    m_method = Method::None;
    m_judged.reset();
    m_asked_for = 0U;
    m_candidates.clear();
    m_attempts.clear();
    m_forgotten = 0U;
    m_replans = 0U;
    m_recipes = 0U;
    m_unconfirmed = 0U;
    m_kept.assign(m_keep.size(), {});
    m_agenda.reset();
}

// -----------------------------------------------------------------------------
//! The question a fact answers, written as Inquiry::Question::key:
//! "expected espresso" for (expected espresso table2).
static std::string questionOf(ToldFact const& p_fact)
{
    std::string key = p_fact.predicate;
    for (std::size_t i = 0U; i + 1U < p_fact.args.size(); ++i)
    {
        key += " " + p_fact.args[i];
    }
    return lowerCase(key);
}

// -----------------------------------------------------------------------------
bool Supervisor::isKnown(ToldFact const& p_fact) const
{
    return judge({ { p_fact.predicate, p_fact.args } }) == Truth::True;
}

// -----------------------------------------------------------------------------
void Supervisor::learnt(ToldFact const& p_fact, bool p_known)
{
    m_judged.reset();
    AgendaGoal const* const goal = m_agenda.getCurrent();
    if (goal == nullptr)
    {
        return; // The next goal reads the beliefs.
    }
    if (m_agenda.isParked() &&
        lowerCase(goal->asked.back()) == questionOf(p_fact))
    {
        m_agenda.resume(); // The answer, even the one the robot supposed.
        return;
    }
    // A recipe goes on: it reads the beliefs, and a sequence started twice
    // may drop what it holds.
    if (!p_known && m_method != Method::Recipe && isAbout(*goal, p_fact))
    {
        m_agenda.resume();
    }
}

// -----------------------------------------------------------------------------
bool Supervisor::isAbout(AgendaGoal const& p_goal, ToldFact const& p_fact) const
{
    if (!p_goal.goal.variables.empty() || p_fact.args.empty())
    {
        // Any object may be the one: better a plan made twice than a wrong
        // one.
        return true;
    }
    // The last argument is what is told of the others (belongs ball box):
    // another toy for the same box does not change this plan.
    std::vector<std::string> subjects = p_fact.args;
    if (subjects.size() > 1U)
    {
        subjects.pop_back();
    }
    auto concerns = [&subjects](std::vector<std::string> const& p_args)
    {
        return std::ranges::any_of(
            subjects,
            [&p_args](std::string const& p_subject)
            {
                return std::ranges::any_of(
                    p_args,
                    [&p_subject](std::string const& p_arg)
                    { return lowerCase(p_arg) == lowerCase(p_subject); });
            });
    };
    return std::ranges::any_of(p_goal.goal.literals,
                               [&](Literal const& p_literal)
                               { return concerns(p_literal.atom.args); }) ||
           std::ranges::any_of(m_runner.getPlanner()->plan(),
                               [&](GroundAction const& p_step)
                               { return concerns(p_step.args); });
}

// -----------------------------------------------------------------------------
Truth Supervisor::judge(Literal const& p_literal) const
{
    return m_mission.getKnowledge()->evaluate(p_literal,
                                              m_mission.getCellContext());
}

// -----------------------------------------------------------------------------
MissionDialog* Supervisor::findDialog() const
{
    return m_mission.findDialog() == nullptr ? nullptr : &m_mission.dialog();
}

// -----------------------------------------------------------------------------
std::vector<Truth> const& Supervisor::judgeKept() const
{
    CellContext const& now = m_mission.getCellContext();
    if (!m_judged || *m_judged != now.time)
    {
        m_kept_values = m_mission.getKnowledge()->evaluate(m_keep, now);
        m_judged = now.time;
    }
    return m_kept_values;
}

// -----------------------------------------------------------------------------
Supervisor::Kept* Supervisor::findKept(AgendaGoal const& p_goal)
{
    if (p_goal.origin != AgendaGoal::Origin::Keep)
    {
        return nullptr;
    }
    auto const found = std::ranges::find(m_keep, p_goal.goal.literals.front());
    return found == m_keep.end()
               ? nullptr
               : &m_kept[static_cast<std::size_t>(found - m_keep.begin())];
}

// -----------------------------------------------------------------------------
void Supervisor::chooseKept()
{
    AgendaGoal const* const current = m_agenda.getCurrent();
    if (m_keep.empty() ||
        (current != nullptr && current->origin != AgendaGoal::Origin::Rest))
    {
        return; // One goal at a time: chosen when the robot is free.
    }
    CellContext const& now = m_mission.getCellContext();
    std::vector<Truth> const& values = judgeKept();
    std::size_t best = m_keep.size();
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0U; k < m_keep.size(); ++k)
    {
        // Unknown is not false: a toy that nobody saw is not on the floor.
        if (now.time < m_kept[k].blocked_until || values[k] != Truth::False)
        {
            continue;
        }
        Atom const& atom = m_keep[k].atom;
        Estimate const* const estimate =
            m_mission.planning().findEstimate(atom.predicate);
        double const work =
            (estimate == nullptr ? std::nullopt : (*estimate)(now, atom.args))
                .value_or(std::numeric_limits<double>::infinity());
        if (best == m_keep.size() || work < least)
        {
            best = k;
            least = work;
        }
    }
    m_agenda.setKept(
        best == m_keep.size()
            ? std::nullopt
            : std::optional(AgendaGoal{ .origin = AgendaGoal::Origin::Keep,
                                        .goal = { { m_keep[best] } },
                                        .asked = m_kept[best].asked }));
}

// -----------------------------------------------------------------------------
Status Supervisor::decide()
{
    if (m_runner.isPaused())
    {
        m_deadline += m_mission.getCellContext().dt;
    }
    else
    {
        chooseKept();
        if (m_agenda.hasNext())
        {
            nextGoal();
        }
        work();
    }
    // Without anybody to serve, the run ends with the last goal. A robot that
    // keeps something true never ends.
    return findDialog() != nullptr || !m_keep.empty() || !m_agenda.isDone()
               ? Status::RUNNING
           : m_agenda.countFailed() > m_forgotten ? Status::FAILURE
                                                  : Status::SUCCESS;
}

// -----------------------------------------------------------------------------
void Supervisor::stop()
{
    m_agenda.stop();
    drop();
}

// -----------------------------------------------------------------------------
bool Supervisor::cancel(GoalId p_goal)
{
    AgendaGoal const* const current = m_agenda.getCurrent();
    bool const in_progress = current != nullptr && current->id == p_goal;
    if (!m_agenda.cancel(p_goal))
    {
        return false;
    }
    if (in_progress)
    {
        drop();
    }
    return true;
}

// -----------------------------------------------------------------------------
void Supervisor::cancel()
{
    m_agenda.clear();
    drop();
}

// -----------------------------------------------------------------------------
void Supervisor::drop()
{
    (void)close(Attempt::Result::Dropped);
    m_runner.drop();
    m_method = Method::None;
}

// -----------------------------------------------------------------------------
void Supervisor::work()
{
    if (!m_agenda.isRunning())
    {
        bool const dropped = close(Attempt::Result::Dropped);
        if (dropped || findDialog() != nullptr)
        {
            // A goal dropped (stop, cancel, another request): its skills end.
            // A run without a person keeps its last plan, for the report.
            m_runner.drop();
            m_method = Method::None;
        }
        return;
    }
    if (m_method == Method::Investigate)
    {
        investigate();
        return;
    }
    Status const status = m_runner.tick();
    bool const over = status == Status::SUCCESS || status == Status::FAILURE;
    if (m_method == Method::Look)
    {
        if (over)
        {
            endLook();
        }
    }
    else if (m_method == Method::Plan)
    {
        if (over)
        {
            endPlan();
        }
    }
    else if (over || m_mission.getCellContext().time >= m_deadline)
    {
        endRecipe(status);
    }
}

// -----------------------------------------------------------------------------
void Supervisor::nextGoal()
{
    (void)close(Attempt::Result::Dropped);
    AgendaGoal const& goal = m_agenda.start();
    if (Kept* const kept = findKept(goal))
    {
        // Whatever ends this goal, the robot turns to the others first.
        kept->blocked_until = m_mission.getCellContext().time + m_role.retry;
    }
    begin();
}

// -----------------------------------------------------------------------------
void Supervisor::begin()
{
    AgendaGoal const& goal = *m_agenda.getCurrent();
    if (!chooseObjects())
    {
        return;
    }
    m_next_recipe = 0U;
    m_exclusive = false;
    m_tried = false;
    for (Recipe const& recipe : m_role.recipes)
    {
        if (!match(recipe, goal.goal))
        {
            continue;
        }
        m_exclusive = m_exclusive || recipe.exclusive;
        if (judge(goal.goal.literals.front()) == Truth::True)
        {
            // The planner sees it alone; a tree would do the work again.
            m_runner.drop();
            record("nothing to do", Attempt::Result::Reached, {});
            conclude(PlanFailure::None);
            return;
        }
    }
    nextMethod();
}

// -----------------------------------------------------------------------------
bool Supervisor::chooseObjects()
{
    Resolution const found = resolve(m_agenda.getCurrent()->goal,
                                     *m_mission.getKnowledge(),
                                     m_mission.getCellContext());
    m_agenda.refine(found.goal);
    bool const sure = found.outcome != Resolution::Outcome::Unknown;
    switch (found.outcome)
    {
        case Resolution::Outcome::Found:
            return true;
        case Resolution::Outcome::Unknown:
            if (look(found.missing))
            {
                return false;
            }
            [[fallthrough]];
        case Resolution::Outcome::Several:
            if (found.variable && findDialog() != nullptr)
            {
                askWhich(*found.variable, found.objects, sure);
                return false;
            }
            break;
        case Resolution::Outcome::None:
            break;
    }
    if (!found.variable)
    {
        failToChoose(PlanFailure::NotNow,
                     joined(found.goal.now,
                            " and ",
                            [](Literal const& p_literal)
                            { return toString(p_literal); }) +
                         (sure ? ": not true now"
                               : ": the robot does not know whether it is true "
                                 "now"));
        return false;
    }
    failToChoose(PlanFailure::NoObject,
                 !sure ? "the robot does not know which object fits: " +
                             joined(found.objects, ", ") + " may"
                 : found.objects.empty()
                     ? "no object fits"
                     : "?" + found.variable->name + " may be " +
                           choiceOf(found.objects) + ": say which one");
    return false;
}

// -----------------------------------------------------------------------------
bool Supervisor::look(std::vector<Atom> const& p_missing)
{
    std::vector<LookRule> const& rules = m_mission.planning().getLooks();
    for (Atom const& fact : p_missing)
    {
        auto const rule =
            std::ranges::find(rules, fact.predicate, &LookRule::predicate);
        if (rule == rules.end())
        {
            continue;
        }
        std::string const text = expand(rule->goal, fact.args);
        std::vector<std::string> const& looked = m_agenda.getCurrent()->looked;
        if (std::ranges::find(looked, text) != looked.end())
        {
            continue;
        }
        Goal const goal = require(parseGoal(text)); // Checked at the start.
        m_looking = text;
        m_method = Method::Look;
        record("look: " + text, Attempt::Result::Running, {});
        Result<void> const started = m_runner.runPlan(goal);
        if (started)
        {
            return true;
        }
        close(Attempt::Result::Failed, started.error());
        m_agenda.addLooked(text);
    }
    m_method = Method::None;
    return false;
}

// -----------------------------------------------------------------------------
void Supervisor::endLook()
{
    PlanExecutor const& plan = *m_runner.getPlanner();
    m_replans += plan.replans();
    bool const done = plan.getFailureCause() == PlanFailure::None;
    close(done ? Attempt::Result::Reached : Attempt::Result::Failed,
          done ? "" : plan.failure());
    // Not again, whatever the robot saw: the next fact, or a person.
    m_agenda.addLooked(std::exchange(m_looking, {}));
    begin();
}

// -----------------------------------------------------------------------------
void Supervisor::askWhich(Parameter const& p_variable,
                          std::vector<std::string> p_objects,
                          bool p_sure)
{
    AgendaGoal const& goal = *m_agenda.getCurrent();
    findDialog()->askWhich(p_variable.type, p_objects, goal.speaker, p_sure);
    m_variable = p_variable.name;
    m_candidates = std::move(p_objects);
    m_unsure = !p_sure;
    m_asked_for = goal.id;
    m_asked_at = m_mission.team().time();
    m_agenda.park("which " + p_variable.name);
    m_runner.drop();
    m_method = Method::None;
}

// -----------------------------------------------------------------------------
void Supervisor::failToChoose(PlanFailure p_failure, std::string p_why)
{
    m_runner.drop();
    record("choose", Attempt::Result::Failed, std::move(p_why));
    conclude(p_failure);
}

// -----------------------------------------------------------------------------
bool Supervisor::choose(std::string_view p_object)
{
    if (m_candidates.empty() || !m_agenda.isParked() ||
        m_agenda.getCurrent()->id != m_asked_for)
    {
        return false;
    }
    if (p_object.empty() && m_unsure)
    {
        return false; // Any of them is not one that fits.
    }
    std::string const object =
        p_object.empty() ? m_candidates.front() : std::string(p_object);
    if (std::ranges::find(m_candidates, object) == m_candidates.end())
    {
        return false;
    }
    m_agenda.refine(
        robotik::choose(m_agenda.getCurrent()->goal, m_variable, object));
    m_candidates.clear();
    m_agenda.resume();
    return true;
}

// -----------------------------------------------------------------------------
void Supervisor::nextMethod()
{
    Goal const& goal = m_agenda.getCurrent()->goal;
    while (m_next_recipe < m_role.recipes.size())
    {
        Recipe const& recipe = m_role.recipes[m_next_recipe++];
        std::optional<Bindings> const bindings = match(recipe, goal);
        if (bindings && startRecipe(recipe, *bindings))
        {
            return;
        }
    }
    if (m_exclusive)
    {
        m_runner.drop();
        conclude(m_tried ? PlanFailure::Step : PlanFailure::NoPlan);
        return;
    }
    // From the beliefs of now: a recipe may have done a part of the work.
    m_method = Method::Plan;
    record("plan", Attempt::Result::Running, {});
    if (Result<void> const started = m_runner.runPlan(goal); !started)
    {
        close(Attempt::Result::Failed, started.error());
        conclude(PlanFailure::BadSetup);
    }
}

// -----------------------------------------------------------------------------
bool Supervisor::startRecipe(Recipe const& p_recipe, Bindings const& p_bindings)
{
    for (Literal const& condition : p_recipe.when)
    {
        Literal const ground = bind(condition, p_bindings);
        Truth const value = judge(ground);
        if (value != Truth::True)
        {
            record(nameOf(p_recipe),
                   Attempt::Result::Skipped,
                   toString(ground) + " is " +
                       (value == Truth::Unknown ? "not known" : "not true"));
            return false;
        }
    }
    m_runner.drop();
    if (p_recipe.grafcet)
    {
        m_runner.runGrafcet(m_runner.makeGrafcet(*p_recipe.grafcet));
    }
    else
    {
        m_runner.runTree(m_runner.makeTree(p_recipe.behavior_tree, p_bindings));
    }
    m_method = Method::Recipe;
    m_tried = true;
    m_deadline = m_mission.getCellContext().time + p_recipe.timeout;
    record(nameOf(p_recipe), Attempt::Result::Running, {});
    return true;
}

// -----------------------------------------------------------------------------
void Supervisor::endRecipe(Status p_status)
{
    Literal const& goal = m_agenda.getCurrent()->goal.literals.front();
    if (p_status == Status::SUCCESS)
    {
        // The end of a sequence is not a proof: the cup may have fallen.
        Truth const value = judge(goal);
        if (value == Truth::True ||
            (value == Truth::Unknown && !m_mission.getSpec().planner.observed))
        {
            ++m_recipes;
            conclude(PlanFailure::None);
            return;
        }
        close(Attempt::Result::Failed,
              "it ended, but " + toString(goal) +
                  (value == Truth::Unknown ? " is not confirmed"
                                           : " is not true"));
    }
    else
    {
        close(Attempt::Result::Failed,
              p_status == Status::FAILURE ? "the sequence failed"
                                          : "it lasts too long");
    }
    nextMethod();
}

// -----------------------------------------------------------------------------
void Supervisor::endPlan()
{
    PlanExecutor const& plan = *m_runner.getPlanner();
    PlanFailure const cause = plan.getFailureCause();
    AgendaGoal const& goal = *m_agenda.getCurrent();
    m_replans += plan.replans();
    if (cause != PlanFailure::None)
    {
        close(Attempt::Result::Failed, plan.failure());
    }
    // Not for another cause: an answer does not repair a gripper, nor give
    // time to a planner.
    if (cause != PlanFailure::NoPlan || findDialog() == nullptr ||
        goal.origin == AgendaGoal::Origin::Rest)
    {
        conclude(cause);
        return;
    }
    m_inquiry->start(goal, m_mission.getCellContext());
    m_method = Method::Investigate;
    investigate();
}

// -----------------------------------------------------------------------------
void Supervisor::investigate()
{
    std::optional<bool> const found =
        m_inquiry->search(m_mission.getCellContext());
    if (!found)
    {
        return; // The planner searches.
    }
    if (!*found)
    {
        conclude(PlanFailure::NoPlan);
        return;
    }
    AgendaGoal const& goal = *m_agenda.getCurrent();
    Inquiry::Question const& question = m_inquiry->getQuestion();
    findDialog()->ask(*question.rule, question.known, goal.speaker);
    m_asked_for = goal.id;
    m_asked_at = m_mission.team().time();
    m_agenda.park(question.key);
    if (Kept* const kept = findKept(goal))
    {
        kept->asked = goal.asked;
    }
    m_runner.drop();
    m_method = Method::None;
}

// -----------------------------------------------------------------------------
void Supervisor::watchQuestion()
{
    MissionDialog& dialog = *findDialog();
    bool const waits = m_agenda.isParked();
    if (m_asked_for != 0U &&
        (!waits || m_agenda.getCurrent()->id != m_asked_for))
    {
        // The goal is cancelled, replaced, or goes on without the answer:
        // nobody needs it any more.
        dialog.withdrawQuestion();
        m_asked_for = 0U;
        m_candidates.clear();
    }
    if (!waits)
    {
        return;
    }
    if (!dialog.isTalking())
    {
        // The person does not know, or talked about something else: the
        // conversation said why it stops.
        m_agenda.end(false);
    }
    else if (m_mission.team().time() - m_asked_at > m_role.patience)
    {
        AgendaGoal const goal = *m_agenda.getCurrent();
        dialog.dropQuestion();
        m_agenda.end(false);
        dialog.concluded(goal,
                         m_candidates.empty() ? PlanFailure::NoPlan
                                              : PlanFailure::NoObject,
                         false);
    }
}

// -----------------------------------------------------------------------------
void Supervisor::conclude(PlanFailure p_failure)
{
    AgendaGoal const goal = *m_agenda.getCurrent();
    bool const reached = p_failure == PlanFailure::None;
    bool const sure = reached && isConfirmed(goal.goal);
    if (reached)
    {
        close(Attempt::Result::Reached,
              sure ? "" : "but the robot cannot see that it is done");
        m_unconfirmed +=
            sure || goal.origin == AgendaGoal::Origin::Rest ? 0U : 1U;
    }
    if (Kept* const kept = findKept(goal))
    {
        // Done, then undone by somebody: at once. Failed: later.
        kept->blocked_until =
            reached ? Seconds{}
                    : m_mission.getCellContext().time + m_role.retry;
    }
    m_agenda.end(reached);
    m_method = Method::None;
    chooseKept();
    if (MissionDialog* const dialog = findDialog())
    {
        dialog->concluded(goal, p_failure, sure);
        m_runner.drop();
    }
}

// -----------------------------------------------------------------------------
std::optional<Bindings> Supervisor::match(Recipe const& p_recipe,
                                          Goal const& p_goal) const
{
    // A goal of several literals is one state to reach: a recipe for one of
    // them may undo another. A recipe does not choose an object: the planner
    // does.
    if (p_goal.literals.size() != 1U || !p_goal.literals.front().positive ||
        !p_goal.variables.empty())
    {
        return std::nullopt;
    }
    Atom const& wanted = p_goal.literals.front().atom;
    Atom const& known = p_recipe.achieves.atom;
    if (wanted.predicate != known.predicate ||
        wanted.args.size() != known.args.size())
    {
        return std::nullopt;
    }
    std::vector<std::string> const ids =
        m_mission.getKnowledge()->ids(wanted.args);
    Bindings bindings;
    for (std::size_t i = 0U; i < known.args.size(); ++i)
    {
        std::string const& arg = known.args[i];
        bool const same =
            arg.starts_with('?')
                ? bindings.emplace(arg.substr(1U), ids[i]).first->second ==
                      ids[i]
                : arg == lowerCase(ids[i]);
        if (!same)
        {
            return std::nullopt;
        }
    }
    return bindings;
}

// -----------------------------------------------------------------------------
bool Supervisor::isConfirmed(Goal const& p_goal) const
{
    return m_mission.getKnowledge()->evaluate(
               p_goal, m_mission.getCellContext()) == Truth::True;
}

// -----------------------------------------------------------------------------
void Supervisor::record(std::string p_method,
                        Attempt::Result p_result,
                        std::string p_why)
{
    if (m_attempts.size() >= MAX_ATTEMPTS)
    {
        m_attempts.erase(m_attempts.begin());
    }
    Seconds const now = m_mission.getCellContext().time;
    m_attempts.push_back({ .goal = toString(m_agenda.getCurrent()->goal),
                           .method = std::move(p_method),
                           .start = now,
                           .end = now,
                           .result = p_result,
                           .why = std::move(p_why) });
}

// -----------------------------------------------------------------------------
bool Supervisor::close(Attempt::Result p_result, std::string p_why)
{
    if (m_attempts.empty() ||
        m_attempts.back().result != Attempt::Result::Running)
    {
        return false;
    }
    Attempt& attempt = m_attempts.back();
    attempt.result = p_result;
    attempt.why = std::move(p_why);
    attempt.end = m_mission.getCellContext().time;
    return true;
}

// -----------------------------------------------------------------------------
void Supervisor::measure(Metrics& p_metrics) const
{
    p_metrics.set("mission.done", m_agenda.countDone());
    p_metrics.set("mission.failed", m_agenda.countFailed());
    p_metrics.set("mission.waiting",
                  static_cast<double>(m_agenda.countWaiting()));
    p_metrics.set("mission.questions", m_agenda.countQuestions());
    p_metrics.set("mission.replans", m_replans);
    p_metrics.set("mission.recipes", m_recipes);
    p_metrics.set("mission.unconfirmed", m_unconfirmed);
    if (!m_kept.empty())
    {
        // What a person can rely on: the toys in place, those that are not,
        // and those the robot does not know about.
        std::uint32_t satisfied = 0U;
        std::uint32_t violated = 0U;
        std::uint32_t unknown = 0U;
        for (Truth const value : judgeKept())
        {
            ++(value == Truth::Unknown ? unknown
               : value == Truth::True  ? satisfied
                                       : violated);
        }
        p_metrics.set("mission.keep.satisfied", satisfied);
        p_metrics.set("mission.keep.violated", violated);
        p_metrics.set("mission.keep.unknown", unknown);
        p_metrics.set("mission.broken", violated); // The older name.
    }
}

} // namespace robotik
