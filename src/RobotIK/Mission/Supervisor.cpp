// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Supervisor.hpp"

#include "MethodRunner.hpp"

#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The variables of a literal, without their @c ?.
static std::vector<std::string> variablesOf(Literal const& p_literal)
{
    std::vector<std::string> result;
    for (std::string const& arg : p_literal.atom.args)
    {
        if (arg.starts_with('?') &&
            std::ranges::find(result, arg.substr(1U)) == result.end())
        {
            result.push_back(arg.substr(1U));
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
//! What a person calls a recipe: the name of its file.
static std::string nameOf(Recipe const& p_recipe)
{
    return (p_recipe.grafcet ? p_recipe.grafcet->file : p_recipe.behavior_tree)
        .filename()
        .string();
}

// -----------------------------------------------------------------------------
Supervisor::Supervisor(Mission& p_mission,
                       MethodRunner& p_runner,
                       RoleSpec p_role,
                       PlannerSpec p_planner)
    : m_mission(p_mission),
      m_runner(p_runner),
      m_role(std::move(p_role)),
      m_planner(std::move(p_planner)),
      m_agenda(m_role)
{
}

// -----------------------------------------------------------------------------
void Supervisor::check()
{
    // The executor checks the domain, the facts and the goals, as for a goal
    // of the scenario.
    PlannerSpec all = m_planner;
    all.method = PlannerMethod::Search;
    all.goal = m_role.goals;
    all.goal.insert(all.goal.end(), m_role.rest.begin(), m_role.rest.end());
    (void)m_runner.makePlan(all);
    PlanningDomain const& planning = m_mission.planning();
    for (Literal const& served : m_role.serve)
    {
        std::string const where = "mission.serve: " + toString(served) + ": ";
        (void)checkLiteral(served, where);
        if (std::ranges::count_if(m_role.serve,
                                  [&served](Literal const& p_other) noexcept
                                  {
                                      return p_other.atom.predicate ==
                                             served.atom.predicate;
                                  }) > 1)
        {
            throw std::runtime_error(where + "a predicate is served once");
        }
        if (std::ranges::find(planning.getOffered(), served.atom.predicate) ==
            planning.getOffered().end())
        {
            throw std::runtime_error(where +
                                     "the logic does not offer this goal "
                                     "(PlanningDomain::offer)");
        }
    }
    for (Recipe const& recipe : m_role.recipes)
    {
        checkRecipe(recipe);
    }
    m_kept.clear();
    m_kept_goals.clear();
    for (Literal const& kept : m_role.keep)
    {
        // The polarity is free: (not (on_floor ?toy)).
        std::string const where = "mission.keep: " + toString(kept) + ": ";
        std::vector<std::string> const& types =
            checkLiteral({ kept.atom, true }, where);
        Knowledge const& knowledge = getKnowledge();
        if (!knowledge.canTell(kept.atom.predicate))
        {
            throw std::runtime_error(
                where + "the robot cannot see it: no observer "
                        "(PlanningDomain::observe) and no rule gives it");
        }
        if (knowledge.isOpaque(kept.atom.predicate) &&
            std::ranges::none_of(m_role.recipes,
                                 [&kept](Recipe const& p_recipe)
                                 {
                                     return p_recipe.achieves.atom.predicate ==
                                            kept.atom.predicate;
                                 }))
        {
            throw std::runtime_error(
                where +
                "the planner does not know how to restore it: a rule in C++ "
                "or in planner.rules computes it. Write a :derived rule in "
                "the domain, or a recipe that achieves it");
        }
        std::vector<Bindings> const objects = bindingsOf(kept, types);
        if (objects.empty())
        {
            throw std::runtime_error(where + "the world has no such object");
        }
        for (Bindings const& bindings : objects)
        {
            m_kept.push_back({ .goal = bind(kept, bindings) });
            Literal goal = m_kept.back().goal;
            std::ranges::transform(
                goal.atom.args, goal.atom.args.begin(), lowerCase);
            m_kept_goals.push_back(std::move(goal));
        }
    }
}

// -----------------------------------------------------------------------------
std::vector<Supervisor::Bindings>
Supervisor::bindingsOf(Literal const& p_literal,
                       std::vector<std::string> const& p_types) const
{
    std::vector<Bindings> all{ {} };
    std::vector<std::string> const& args = p_literal.atom.args;
    for (std::string const& variable : variablesOf(p_literal))
    {
        auto const place =
            std::ranges::find(args, "?" + variable) - args.begin();
        std::vector<Bindings> longer;
        for (Bindings const& given : all)
        {
            for (PlanningObject const& object : getKnowledge().getObjects())
            {
                if (isA(getKnowledge().getSchema(),
                        object.type,
                        p_types[static_cast<std::size_t>(place)]))
                {
                    longer.push_back(given);
                    longer.back()[variable] = object.id;
                }
            }
        }
        all = std::move(longer);
    }
    return all;
}

// -----------------------------------------------------------------------------
std::vector<std::string> const&
Supervisor::checkLiteral(Literal const& p_literal,
                         std::string const& p_where) const
{
    DomainSchema const& domain = getKnowledge().getSchema();
    auto const predicate = domain.predicates.find(p_literal.atom.predicate);
    if (!p_literal.positive || predicate == domain.predicates.end())
    {
        throw std::runtime_error(
            p_where + (p_literal.positive ? "unknown predicate"
                                          : "a goal to reach is not negative"));
    }
    std::vector<std::string> const& types = predicate->second.types;
    if (Result<void> const fits = getKnowledge().check(p_literal); !fits)
    {
        throw std::runtime_error(p_where + fits.error());
    }
    return types;
}

// -----------------------------------------------------------------------------
void Supervisor::checkRecipe(Recipe const& p_recipe) const
{
    std::string const where =
        "mission.recipes: " + toString(p_recipe.achieves) + ": ";
    std::vector<std::string> const& types =
        checkLiteral(p_recipe.achieves, where);
    std::vector<std::string> const variables = variablesOf(p_recipe.achieves);
    if (p_recipe.behavior_tree.empty() == !p_recipe.grafcet)
    {
        throw std::runtime_error(where +
                                 "give one of a behavior tree and a GRAFCET");
    }
    if (!(p_recipe.timeout.value() > 0.0))
    {
        throw std::runtime_error(where + "the timeout must be positive");
    }
    // The type of a variable is the one of its argument in the goal.
    auto typeOf = [&](std::string const& p_variable) -> std::string const&
    {
        auto const& args = p_recipe.achieves.atom.args;
        return types[static_cast<std::size_t>(
            std::ranges::find(args, "?" + p_variable) - args.begin())];
    };
    for (Literal const& condition : p_recipe.when)
    {
        // The polarity is free here: (not (holding ?cube)).
        std::string const text = where + "when " + toString(condition) + ": ";
        std::vector<std::string> const& wanted =
            checkLiteral({ condition.atom, true }, text);
        for (std::string const& variable : variablesOf(condition))
        {
            if (std::ranges::find(variables, variable) == variables.end())
            {
                throw std::runtime_error(text + "?" + variable +
                                         " is not an argument of the goal");
            }
        }
        // A box is never held: a condition on the wrong variable is false
        // for ever, and the recipe is skipped without a word.
        DomainSchema const& schema = getKnowledge().getSchema();
        for (std::size_t i = 0U; i < wanted.size(); ++i)
        {
            std::string const& arg = condition.atom.args[i];
            if (!arg.starts_with('?'))
            {
                continue;
            }
            std::string const& type = typeOf(arg.substr(1U));
            if (!isA(schema, type, wanted[i]) && !isA(schema, wanted[i], type))
            {
                throw std::runtime_error(text + arg + " is a " + type +
                                         " in the goal, a " + wanted[i] +
                                         " here");
            }
        }
    }
    if (p_recipe.grafcet)
    {
        if (!variables.empty())
        {
            throw std::runtime_error(
                where + "a GRAFCET takes no argument: name the objects");
        }
        if (p_recipe.grafcet->success.empty())
        {
            throw std::runtime_error(
                where + "the GRAFCET needs a success condition, or the "
                        "recipe never ends");
        }
        if (!p_recipe.grafcet->events.empty())
        {
            throw std::runtime_error(
                where + "the events of a GRAFCET are on the clock of the run, "
                        "a recipe starts at any time");
        }
        (void)m_runner.makeGrafcet(*p_recipe.grafcet);
        return;
    }
    // The tree with each object: a skill that one of them does not have is
    // found here, not when a person asks for it.
    for (Bindings const& bindings : bindingsOf(p_recipe.achieves, types))
    {
        (void)m_runner.makeTree(p_recipe.behavior_tree, bindings);
    }
}

// -----------------------------------------------------------------------------
void Supervisor::reset()
{
    m_method = Method::None;
    m_judged.reset();
    m_attempts.clear();
    m_replans = 0U;
    m_recipes = 0U;
    m_unconfirmed = 0U;
    for (Kept& kept : m_kept)
    {
        kept.blocked_until = Seconds{};
        kept.asked.clear();
    }
    m_agenda.reset();
}

// -----------------------------------------------------------------------------
//! The question a fact answers, written as MissionDialog::Question::key:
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
    if (!p_goal.goal_pddl.empty() || p_fact.args.empty())
    {
        return true; // Not known: better a plan made twice than a wrong one.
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
    PlanExecutor const* const plan = m_runner.getPlan();
    return std::ranges::any_of(p_goal.goal,
                               [&](Literal const& p_literal)
                               { return concerns(p_literal.atom.args); }) ||
           (plan != nullptr &&
            std::ranges::any_of(plan->plan(),
                                [&](GroundAction const& p_step)
                                { return concerns(p_step.args); }));
}

// -----------------------------------------------------------------------------
Knowledge const& Supervisor::getKnowledge() const
{
    return *m_runner.getKnowledge();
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
        m_kept_values = getKnowledge().evaluate(m_kept_goals, now);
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
    auto const found =
        std::ranges::find(m_kept, p_goal.goal.front(), &Kept::goal);
    return found == m_kept.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
void Supervisor::chooseKept()
{
    AgendaGoal const* const current = m_agenda.getCurrent();
    if (m_kept.empty() ||
        (current != nullptr && current->origin != AgendaGoal::Origin::Rest))
    {
        return; // One goal at a time: chosen when the robot is free.
    }
    CellContext const& now = m_mission.getCellContext();
    Kept const* best = nullptr;
    double least = std::numeric_limits<double>::infinity();
    std::vector<Truth> const& values = judgeKept();
    for (std::size_t k = 0U; k < m_kept.size(); ++k)
    {
        // Unknown is not false: a toy that nobody saw is not on the floor.
        Kept const& kept = m_kept[k];
        if (now.time < kept.blocked_until || values[k] != Truth::False)
        {
            continue;
        }
        std::optional<double> work;
        if (Estimate const* const estimate =
                m_mission.planning().findEstimate(kept.goal.atom.predicate))
        {
            work = (*estimate)(now, getKnowledge().ids(kept.goal.atom.args));
        }
        double const value =
            work.value_or(std::numeric_limits<double>::infinity());
        if (best == nullptr || value < least)
        {
            best = &kept;
            least = value;
        }
    }
    if (best == nullptr)
    {
        m_agenda.setKept(std::nullopt);
        return;
    }
    m_agenda.setKept(AgendaGoal{ .origin = AgendaGoal::Origin::Keep,
                                 .goal = { best->goal },
                                 .asked = best->asked });
}

// -----------------------------------------------------------------------------
void Supervisor::decide()
{
    if (m_runner.isPaused())
    {
        m_deadline += m_mission.getCellContext().dt;
        return;
    }
    chooseKept();
    if (m_agenda.hasNext())
    {
        nextGoal();
    }
    if (!m_agenda.isRunning())
    {
        bool const dropped = close(Attempt::Result::Dropped);
        if (dropped || m_mission.findDialog() != nullptr)
        {
            // A goal dropped (stop, cancel, another request): its skills end. A run
            // without a person keeps its last plan, for the report.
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
    Status status = m_runner.tick();
    bool const over = status == Status::SUCCESS || status == Status::FAILURE;
    if (m_method == Method::Plan)
    {
        if (over)
        {
            endPlan();
        }
        return;
    }
    if (over || m_mission.getCellContext().time >= m_deadline)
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
    m_next_recipe = 0U;
    m_exclusive = false;
    m_tried = false;
    for (Recipe const& recipe : m_role.recipes)
    {
        if (std::optional<Bindings> const bindings = match(recipe, goal))
        {
            m_exclusive = m_exclusive || recipe.exclusive;
            if (judge(goal.goal.front()) == Truth::True)
            {
                // The planner sees it alone; a tree would do the work again.
                m_runner.drop();
                record("nothing to do", Attempt::Result::Reached, {});
                conclude(PlanFailure::None);
                return;
            }
        }
    }
    nextMethod();
}

// -----------------------------------------------------------------------------
void Supervisor::nextMethod()
{
    while (m_next_recipe < m_role.recipes.size())
    {
        Recipe const& recipe = m_role.recipes[m_next_recipe++];
        std::optional<Bindings> const bindings =
            match(recipe, *m_agenda.getCurrent());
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
    startPlan();
}

// -----------------------------------------------------------------------------
bool Supervisor::startRecipe(Recipe const& p_recipe, Bindings const& p_bindings)
{
    for (Literal const& condition : p_recipe.when)
    {
        Literal const ground = bind(condition, p_bindings);
        Truth const value = judge(ground);
        if (value != (condition.positive ? Truth::True : Truth::False))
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
void Supervisor::startPlan()
{
    AgendaGoal const& goal = *m_agenda.getCurrent();
    m_method = Method::Plan;
    PlannerSpec spec = m_planner;
    spec.goal = goal.goal;
    spec.goal_pddl = goal.goal_pddl;
    m_runner.drop();
    record("plan", Attempt::Result::Running, {});
    try
    {
        m_runner.runPlan(m_runner.makePlan(spec));
    }
    catch (std::runtime_error const& error)
    {
        // The goals of the role are checked at the start: this one comes
        // from a person, and must not stop the robot.
        if (goal.origin != AgendaGoal::Origin::Request)
        {
            throw;
        }
        close(Attempt::Result::Failed, error.what());
        conclude(PlanFailure::BadSetup);
    }
}

// -----------------------------------------------------------------------------
void Supervisor::endRecipe(Status p_status)
{
    Literal const& goal = m_agenda.getCurrent()->goal.front();
    if (p_status == Status::SUCCESS)
    {
        // The end of a sequence is not a proof: the cup may have fallen.
        Truth const value = judge(goal);
        if (value == Truth::True ||
            (value == Truth::Unknown && !m_planner.observed))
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
    PlanExecutor const& plan = *m_runner.getPlan();
    PlanFailure const cause = plan.getFailureCause();
    m_replans += plan.replans();
    if (cause != PlanFailure::None)
    {
        close(Attempt::Result::Failed, plan.failure());
    }
    MissionDialog* const dialog = findDialog();
    if (cause == PlanFailure::NoPlan && dialog != nullptr &&
        m_agenda.getCurrent()->origin != AgendaGoal::Origin::Rest)
    {
        // Not for another cause: an answer does not repair a gripper, nor
        // give time to a planner.
        dialog->prepareQuestions(m_mission, *m_agenda.getCurrent());
        m_method = Method::Investigate;
        investigate();
        return;
    }
    conclude(cause);
}

// -----------------------------------------------------------------------------
void Supervisor::investigate()
{
    std::optional<std::string> question =
        findDialog()->nextQuestion(m_mission, *m_agenda.getCurrent());
    if (!question)
    {
        return; // The planner searches.
    }
    if (question->empty())
    {
        conclude(PlanFailure::NoPlan);
        return;
    }
    m_agenda.park(std::move(*question));
    if (Kept* const kept = findKept(*m_agenda.getCurrent()))
    {
        kept->asked = m_agenda.getCurrent()->asked;
    }
    m_runner.drop();
    m_method = Method::None;
}

// -----------------------------------------------------------------------------
void Supervisor::conclude(PlanFailure p_failure)
{
    AgendaGoal const goal = *m_agenda.getCurrent();
    bool const reached = p_failure == PlanFailure::None;
    bool const sure = reached && isConfirmed(goal);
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
std::optional<Supervisor::Bindings>
Supervisor::match(Recipe const& p_recipe, AgendaGoal const& p_goal) const
{
    // A goal of several literals is one state to reach: a recipe for one of
    // them may undo another.
    if (p_goal.goal.size() != 1U || !p_goal.goal_pddl.empty() ||
        !p_goal.goal.front().positive)
    {
        return std::nullopt;
    }
    Atom const& wanted = p_goal.goal.front().atom;
    Atom const& known = p_recipe.achieves.atom;
    if (wanted.predicate != known.predicate ||
        wanted.args.size() != known.args.size())
    {
        return std::nullopt;
    }
    Bindings bindings;
    for (std::size_t i = 0U; i < known.args.size(); ++i)
    {
        std::string const name = lowerCase(wanted.args[i]);
        if (!known.args[i].starts_with('?'))
        {
            if (known.args[i] != name)
            {
                return std::nullopt;
            }
            continue;
        }
        std::string const id = getKnowledge().ids({ name }).front();
        auto const [given, added] =
            bindings.emplace(known.args[i].substr(1U), id);
        if (!added && given->second != id)
        {
            return std::nullopt;
        }
    }
    return bindings;
}

// -----------------------------------------------------------------------------
Literal Supervisor::bind(Literal p_literal, Bindings const& p_bindings)
{
    for (std::string& arg : p_literal.atom.args)
    {
        if (arg.starts_with('?'))
        {
            arg = p_bindings.at(arg.substr(1U));
        }
    }
    return p_literal;
}

// -----------------------------------------------------------------------------
bool Supervisor::isConfirmed(AgendaGoal const& p_goal) const
{
    return p_goal.goal_pddl.empty() &&
           std::ranges::all_of(p_goal.goal,
                               [this](Literal const& p_literal)
                               {
                                   return judge(p_literal) ==
                                          (p_literal.positive ? Truth::True
                                                              : Truth::False);
                               });
}

// -----------------------------------------------------------------------------
Truth Supervisor::judge(Literal const& p_literal) const
{
    Atom atom = p_literal.atom;
    std::ranges::transform(atom.args, atom.args.begin(), lowerCase);
    return getKnowledge().evaluate(atom, m_mission.getCellContext());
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
    AgendaGoal const& goal = *m_agenda.getCurrent();
    std::string text = goal.goal_pddl;
    for (Literal const& literal : goal.goal)
    {
        text += (text.empty() ? "" : " ") + toString(literal);
    }
    Seconds const now = m_mission.getCellContext().time;
    m_attempts.push_back({ .goal = std::move(text),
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
