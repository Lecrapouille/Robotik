// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PlanExecutor.hpp
//! Finds a plan, asks skills to carry out its actions, and checks their results
//! against the robot estimates. It finds another plan when needed.
//!
//! @code
//! state of the beliefs (observers) + facts + objects (kind) + goal
//!   -> problem.pddl -> planner -> plan -> behavior tree (one subtree per step)
//! steps that do not depend on each other run together (PlanGraph.hpp)
//! each step: its nodes (skills), then Check: its effects hold in the beliefs
//! a step fails, an effect is false, the goal is not reached
//!   -> cancel, wait replan.delay (simulated), plan again (replan.max times)
//! @endcode
//!
//! With @c planner.method: @c pabt there is no search: the tree grows
//! backwards from the goal (Backchaining.hpp). It starts with the goal
//! conditions; when it fails on a condition, the actions that make it true
//! are put under it, with their preconditions. Every tick reads the
//! conditions on the beliefs again, so the tree reacts without planning
//! again. An action is atomic, as in PDDL: its preconditions are read
//! before it starts, and the condition it makes true does not stop it.
//! When an action fails, the executor waits replan.delay and tries again
//! (replan.max times). @ref plan lists the actions of the tree, and each
//! growth of the tree is one record of @ref history.
//!
//! By default planning happens inside a step: simulated time does not move
//! during the search, and the search is deterministic (@ref
//! robotik::PlanningOptions). With @c planner.latency or @c
//! planner.background the search runs in its own thread and the robot goes on
//! meanwhile. The beliefs may change before the plan comes: the executor then
//! checks that the plan still works from the beliefs of now. A plan that does
//! not is never started: the executor asks for another one, and when the
//! world changes faster than the search, it waits (replan.delay) and counts a
//! replan.
//!
//! Before each step starts, its plain preconditions are read again on the
//! beliefs: a step whose condition became false is not started, and the
//! executor plans again (with @c planner.verify).
//!
//! @par Contract
//! - Promises: an effect is "done" only when the beliefs show it; with
//!   @c verify: @c observed, only a belief seen after the start of the step.
//!   A step that fails, or an effect not seen, leads to a new plan.
//! - Expects: each action of the domain has a binding, or a skill of its
//!   name.
//! - Errors: an action that nothing runs throws @c std::runtime_error when
//!   the executor is made, with every problem. A goal that does not fit is a
//!   @c Result of @ref robotik::PlanExecutor::start.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Autonomy/Planning/PlanTypes.hpp"
#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Common/Random.hpp"

#include "RobotIK/Common/Status.hpp"
#include "RobotIK/Common/TreeTypes.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Beliefs;
class PlanningEngine;

class SkillScheduler;
struct CellContext;

// ****************************************************************************
//! One call to the planner, kept for the user interface and reports.
//!
//! @code
//! robotik::PlanningRecord const& last = executor.history().back();
//! std::cout << last.cause << " -> " << robotik::toString(last.result.status)
//! << '\n'
//!           << last.problem;
//! @endcode
// ****************************************************************************
struct PlanningRecord
{
    //! Simulated time of the call.
    Seconds time{};
    //! Why this plan: "start", or what went wrong with the previous one.
    std::string cause;
    //! Problem sent to the planner.
    std::string problem;
    //! Answer of the planner.
    PlanningResult result;
    //! Atoms read on the beliefs to build the problem (entity ids).
    std::vector<ObservedAtom> observed;
    //! Behavior tree run for this plan, empty if none.
    std::string tree;
};

// ****************************************************************************
//! Life cycle of the executor within one episode.
// ****************************************************************************
enum class PlanState : std::uint8_t
{
    Idle,      //!< No goal.
    Planning,  //!< A plan is due at the next tick.
    Waiting,   //!< Waits replan.delay before planning again.
    Executing, //!< Runs the behavior tree of the plan.
    Succeeded, //!< The goal holds in the beliefs.
    Failed,    //!< No plan, or no replan left.
};

// ----------------------------------------------------------------------------
//! @param p_state State to name.
//! @return Its name, for the user interface and reports.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PlanState p_state);

// ****************************************************************************
//! Why a goal was not reached: what to do next depends on it.
// ****************************************************************************
enum class PlanFailure : std::uint8_t
{
    None,     //!< It did not fail.
    NoPlan,   //!< No plan reaches the goal from the beliefs: a capability or a
              //!< piece of knowledge is missing.
    GaveUp,   //!< The search stopped before the end (time, memory): a plan may
              //!< exist, the problem is too large.
    BadSetup, //!< The planner refused the problem: a mistake in the domain.
    Step, //!< A plan existed, but a skill failed or its effect was not seen.
    Unstable, //!< The world changed faster than the planner.
    NoObject, //!< No object, or more than one, fits what @ref Goal::now says,
              //!< and nobody said which one.
    NotNow,   //!< What @ref Goal::now asks before the start is not true, or the
              //!< robot does not know it.
};

// ----------------------------------------------------------------------------
//! @param p_failure Failure to name.
//! @return Its name, for the user interface and reports.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(PlanFailure p_failure);

// ****************************************************************************
//! Where one step of the current plan is.
// ****************************************************************************
enum class StepStatus : std::uint8_t
{
    Pending, //!< Not reached yet, or running.
    Skipped, //!< Its effects already held in the beliefs: nothing to do.
    Done,    //!< Its skills succeeded and its effects were checked.
    Failed,  //!< A skill failed or an effect was not seen (see failure()).
};

// ----------------------------------------------------------------------------
//! @param p_status Status to name.
//! @return Its name, for the user interface and reports.
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(StepStatus p_status);

// ****************************************************************************
//! Reaches goals through the skills of a robot, one goal after the other.
//!
//! A written behavior tree fixes the order of skills. A planner instead chooses
//! actions from a goal and the current estimates. The executor turns that plan
//! into a tree and runs independent steps together. If a skill fails or an
//! expected result is missing, it can plan again after a delay. The number of
//! attempts is limited. An action result counts only if it was observed after
//! that action started.
//!
//! A mission has one executor for all its goals: the planner keeps the domain
//! in memory. The next goal comes from the agenda (@c Mission::submit).
//! Planning reads the robot estimates. Step order depends on the facts read and
//! changed at each action start and end. A @c forall can therefore add
//! unnecessary waits. The @c pabt method reads only plain preconditions. See
//! doc/concepts/08-pddl-planner.md, "Limits".
//!
//! @code
//! robotik::Knowledge const knowledge({ "pick.domain.pddl" }, entities, domain);
//! robotik::PlanExecutor executor({}, knowledge, domain, factory, skills);
//! robotik::require(executor.start(goal, robotik::Seed(42)));
//! while (executor.tick(context) == robotik::Status::RUNNING)
//!     step();
//! if (executor.state() == robotik::PlanState::Failed)
//!     std::cerr << executor.failure() << '\n';
//! @endcode
// ****************************************************************************
class PlanExecutor
{
public:

    // -------------------------------------------------------------------------
    //! @param p_spec Settings of the planner.
    //! @param p_knowledge Domain, objects and beliefs; it outlives the
    //!   executor.
    //! @param p_domain Bindings of the scenario logic; it outlives the
    //!   executor. An action without binding runs the skill of its name:
    //!   @c (pick_up ?c ?p) runs @c PickUp(?cup, ?place).
    //! @param p_factory Receives the nodes of the trees; it outlives the
    //!   executor.
    //! @param p_skills Runs the skills of the plan; it outlives the executor.
    //! @param p_engine Planner; null: Kairos. A test gives a mock
    //!   (PlanningEngine.hpp is private to the core and its tests).
    //! @throws std::runtime_error listing every action that nothing runs, or
    //!   why the planner refuses the domain.
    // -------------------------------------------------------------------------
    PlanExecutor(PlannerSpec p_spec,
                 Knowledge const& p_knowledge,
                 PlanningDomain const& p_domain,
                 bt::NodeFactory& p_factory,
                 SkillScheduler& p_skills,
                 std::shared_ptr<PlanningEngine> p_engine = {});

    //! Stops the search and the skills of the plan (@ref cancel).
    ~PlanExecutor();

    // -------------------------------------------------------------------------
    //! Takes a goal: the next @ref tick plans for it. The goal in progress is
    //! left and its plans are forgotten.
    //! @param p_goal What to reach.
    //! @param p_seed Seed of the episode, given to the planner.
    //! @return Why it cannot be a goal; the one in progress then goes on.
    // -------------------------------------------------------------------------
    Result<void> start(Goal p_goal, Seed p_seed);

    // -------------------------------------------------------------------------
    //! @param p_goal A goal, as a person or a file wrote it.
    //! @return The goal with the type of its variables
    //!   (@ref Knowledge::complete), or why the domain, the objects or the
    //!   method refuse it.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Goal> check(Goal p_goal) const;

    // -------------------------------------------------------------------------
    //! Plans when due, then ticks the plan.
    //! @param p_context Robot API and beliefs of this tick.
    //! @return @c RUNNING, or @c SUCCESS / @c FAILURE once the run is over;
    //!   @c IDLE without a goal.
    // -------------------------------------------------------------------------
    Status tick(CellContext const& p_context);

    // -------------------------------------------------------------------------
    //! Drops the current plan and plans again at the next tick (user
    //! request). Does not count as a replan.
    //! @param p_cause Why, kept in @ref history.
    // -------------------------------------------------------------------------
    void replan(std::string p_cause);

    // -------------------------------------------------------------------------
    //! Drops the current plan: stops the search in progress and cancels the
    //! skills this plan started, not those of others. The goal stays: the next
    //! tick plans again.
    // -------------------------------------------------------------------------
    void cancel();

    // -------------------------------------------------------------------------
    //! As @ref cancel, and forgets the goal: a tick does nothing until
    //! @ref start. The last plan stays readable, for a report.
    // -------------------------------------------------------------------------
    void stop();

    // -------------------------------------------------------------------------
    //! Asks whether the goal could be reached from other beliefs: what the
    //! robot would know after the answer of a person. Nothing is executed.
    //! Use it once the run failed; it searches as a plan does, in its own
    //! thread with @c latency or @c background.
    //! @param p_supposed Context holding the supposed beliefs; read now, not
    //!   kept.
    // -------------------------------------------------------------------------
    void probe(CellContext const& p_supposed);

    // -------------------------------------------------------------------------
    //! @param p_context Context of now, for its time.
    //! @return True when the state of @ref probe has a plan, false when it has
    //!   none or the search gave up; nothing while it searches.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<bool> getProbe(CellContext const& p_context);

    //! @return True between @ref probe and the answer of @ref getProbe.
    [[nodiscard]] bool isProbing() const
    {
        return m_probe.has_value();
    }

    // -------------------------------------------------------------------------
    //! @param p_context Robot API and beliefs.
    //! @return The PDDL problem the planner would get now.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string problem(CellContext const& p_context) const;

    // --- Introspection ------------------------------------------------------

    //! @return What the plan must reach.
    [[nodiscard]] Goal const& getGoal() const
    {
        return m_goal;
    }

    //! @return Settings of the planner.
    [[nodiscard]] PlannerSpec const& spec() const
    {
        return m_spec;
    }

    //! @return What the robot believes, as facts of the domain.
    [[nodiscard]] Knowledge const& getKnowledge() const
    {
        return m_knowledge;
    }

    //! @return Every call to the planner for this goal.
    [[nodiscard]] std::vector<PlanningRecord> const& history() const
    {
        return m_history;
    }

    //! @return Steps of the current plan (entity ids as arguments).
    [[nodiscard]] std::vector<GroundAction> const& plan() const
    {
        return m_plan;
    }

    //! @return Count of steps of the current plan done (or skipped) and
    //!   checked; with parallel steps, not always the first ones.
    [[nodiscard]] std::size_t done() const
    {
        return m_done;
    }

    // -------------------------------------------------------------------------
    //! @return What each step of the current plan waits for before it starts
    //!   and before it ends (see PlanGraph.hpp). A chain when the plan runs
    //!   step by step.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<StepOrder> const& order() const
    {
        return m_order;
    }

    //! @return True when step @p_step has started and is not over: several
    //!   at once when the plan runs steps together.
    [[nodiscard]] bool running(std::size_t p_step) const;

    //! @return Status of each step of the current plan.
    [[nodiscard]] std::vector<StepStatus> const& steps() const
    {
        return m_steps;
    }

    //! @return Where the executor is in the episode.
    [[nodiscard]] PlanState state() const
    {
        return m_state;
    }

    //! @return True while a search runs in its own thread: the robot waits
    //!   for a plan (state @c Planning).
    [[nodiscard]] bool isThinking() const
    {
        return m_request.has_value();
    }

    //! @return Why the goal was not reached; @c None unless the state is
    //!   @c Failed.
    [[nodiscard]] PlanFailure getFailureCause() const
    {
        return m_state == PlanState::Failed ? m_cause : PlanFailure::None;
    }

    //! @return Last thing that went wrong, empty if none.
    [[nodiscard]] std::string const& failure() const
    {
        return m_failure;
    }

    //! @return Number of replans for this goal.
    [[nodiscard]] std::uint32_t replans() const
    {
        return m_replans;
    }

    //! @return The tree grown from the goal (@c planner.method: @c pabt);
    //!   its actions are the steps of @ref plan, in the same order.
    [[nodiscard]] BackchainTree const& backchain() const
    {
        return m_backchain;
    }
    //! @return Tree of the current plan, or null. Include
    //!   @c RobotIK/Autonomy/Skills/SkillNodes.hpp to walk it.
    [[nodiscard]] bt::Tree const* tree() const;

    //! @param p_step A step of a plan.
    //! @return Behavior tree nodes of the step, arguments replaced.
    [[nodiscard]] std::vector<std::string>
    nodes(GroundAction const& p_step) const;

private:

    //! Finds which nodes run each action, and lists the actions without one.
    void bindActions(PlanningDomain const& p_domain);
    //! One tick in @ref PlanState::Planning: the search, or the tree of PA-BT.
    void search();
    //! One tick in @ref PlanState::Executing: ticks the tree, then plans again
    //! or grows it when a step failed.
    void execute();
    //! Asks for a plan, and compiles it once it is there.
    void plan(std::string p_cause);
    //! Reads the beliefs and builds the problem.
    [[nodiscard]] PlanningRecord request(CellContext const& p_context,
                                         std::string p_cause) const;
    //! Options of a search: preset, seed, safety net.
    [[nodiscard]] PlanningOptions getOptions() const;
    //! True when a search runs in its own thread.
    [[nodiscard]] bool isThreaded() const
    {
        return m_spec.latency.value() > 0.0 || m_spec.background;
    }
    //! True when the answer to @p p_request may be used now.
    [[nodiscard]] bool isDue(PlanningRecord const& p_request,
                             CellContext const& p_context) const;
    //! True when every event an event waits for happened.
    [[nodiscard]] bool allReached(std::vector<PlanEvent> const& p_events) const;
    //! Uses an answer of the planner: compiles the plan, or tries again.
    void accept(PlanningRecord p_record);
    //! Orders the steps and builds the behavior tree of the plan.
    void compile();
    //! Builds the tree of a text and starts it.
    void build(std::string const& p_text);
    //! Blackboard values of a step, arguments replaced.
    [[nodiscard]] std::vector<std::pair<std::string, std::string>>
    parameters(GroundAction const& p_step) const;
    //! "2. (pick red_cube)".
    [[nodiscard]] std::string title(std::size_t p_step) const;
    //! PA-BT: builds the behavior tree of @ref m_backchain.
    void compileBackchain(std::string p_cause);
    //! PA-BT: puts the actions that make true the first condition that
    //! failed at the last tick under it. @return False when none can be.
    [[nodiscard]] bool grow();
    //! PA-BT: true when a literal holds, for a closed world: unknown is false.
    [[nodiscard]] bool holds(Literal const& p_literal) const;
    //! PA-BT tree node: SUCCESS when condition @p_condition holds.
    [[nodiscard]] bt::Status condition(std::size_t p_condition);
    //! PA-BT: true while action @p_action runs in the tree.
    [[nodiscard]] bool acting(std::size_t p_action) const;
    //! Ends the episode in @ref PlanState::Failed.
    void fail(std::string p_why, PlanFailure p_failure);
    //! Waits replan.delay then plans again, or fails when no replan is left.
    void retry(std::string p_cause, PlanFailure p_failure = PlanFailure::Step);
    //! Tree node: SUCCESS when no plain precondition of @p_step is false.
    [[nodiscard]] bt::Status mayStart(std::size_t p_step);
    //! Tree node: SUCCESS when the effects of @p_step hold (or verify is off).
    [[nodiscard]] bt::Status verify(std::size_t p_step);
    //! Tree node: SUCCESS when every effect of @p_step already holds.
    [[nodiscard]] bt::Status skip(std::size_t p_step);
    //! SUCCESS once @p_step may start (marks it started), else RUNNING.
    [[nodiscard]] bt::Status ready(std::size_t p_step);
    //! SUCCESS once @p_step may end, else RUNNING.
    [[nodiscard]] bt::Status mayEnd(std::size_t p_step) const;
    //! The event happened: a start once the step started, an end once it is
    //! done or skipped.
    [[nodiscard]] bool reached(PlanEvent const& p_event) const;
    //! Marks @p_step finished (done or skipped) and counts it.
    void finish(std::size_t p_step, StepStatus p_status);
    //! Step a failed tree failed at: one with a failed skill, else the first
    //! one running.
    [[nodiscard]] std::size_t failingStep() const;
    //! Partial order of @ref m_plan (a chain unless spec.parallel).
    [[nodiscard]] std::vector<StepOrder> partialOrder() const;
    //! Plain effects of a step, as ground literals (PDDL names);
    //! @p_partial tells that some effects cannot be checked.
    [[nodiscard]] std::vector<Literal> effects(std::size_t p_step,
                                               bool& p_partial) const;
    //! True when the atom is known and every belief it names was observed
    //! at or after @p_since (the @c observed check).
    [[nodiscard]] bool seenSince(Literal const& p_literal,
                                 Seconds p_since) const;
    //! Empty when the goal holds; else which goal literal is false.
    [[nodiscard]] std::string missingGoal() const;
    //! Explains why the tree failed: the step and its failed skill.
    [[nodiscard]] std::string stepFailure() const;
    //! PDDL problem from observed atoms, facts, objects and goal.
    [[nodiscard]] std::string
    problemOf(std::vector<ObservedAtom> const& p_observed,
              Beliefs const& p_beliefs) const;
    //! @return The value of a literal in the beliefs of this tick.
    [[nodiscard]] Truth now(Literal const& p_literal) const;
    //! @return A clock reading @ref m_now.
    [[nodiscard]] TreeClock treeClock() const;

private:

    //! Settings of the planner.
    PlannerSpec m_spec;
    //! Predicates, objects and their values.
    Knowledge const& m_knowledge;
    //! Factory of the tree nodes.
    bt::NodeFactory& m_factory;
    //! Scheduler running the skills.
    SkillScheduler& m_skills;
    //! The planner.
    std::shared_ptr<PlanningEngine> m_engine;
    //! Nodes of each action.
    std::map<std::string, ActionBinding, std::less<>> m_bindings;

    //! What to reach.
    Goal m_goal;
    //! Seed of the episode.
    std::uint64_t m_seed = 0U;
    //! Where the executor is in the episode.
    PlanState m_state = PlanState::Idle;
    //! Simulated time to plan again, in @ref PlanState::Waiting.
    Seconds m_resume{};
    //! Replans for this goal.
    std::uint32_t m_replans = 0U;
    //! The search in progress in the thread of the planner, or nothing.
    std::optional<PlanningRecord> m_request;
    //! Plans dropped in a row because the beliefs changed during the search.
    std::uint32_t m_stale = 0U;
    //! Why the last try failed.
    PlanFailure m_cause = PlanFailure::None;
    //! The question of @ref probe, or nothing.
    std::optional<PlanningRecord> m_probe;
    //! Last thing that went wrong.
    std::string m_failure;
    //! Every call to the planner.
    std::vector<PlanningRecord> m_history;
    //! Steps of the current plan.
    std::vector<GroundAction> m_plan;
    //! Steps done or skipped.
    std::size_t m_done = 0U;
    //! Status of each step.
    std::vector<StepStatus> m_steps;
    //! Partial order of the plan.
    std::vector<StepOrder> m_order;
    //! The start of each step happened.
    std::vector<bool> m_started;
    //! Simulated time each step started.
    std::vector<Seconds> m_start_times;
    //! Set by a failed check: why the tree failed.
    std::string m_check_failure;
    //! Context of the tick in progress, for the check nodes.
    CellContext const* m_context = nullptr;
    //! Blackboard of the tree (step parameters).
    std::shared_ptr<bt::Blackboard> m_blackboard;
    //! Tree of the current plan.
    std::unique_ptr<bt::Tree> m_tree;
    //! Time of the context of the last tick: the clock of the trees.
    Seconds m_now{};
    //! PA-BT: the tree grown from the goal.
    BackchainTree m_backchain;
    //! PA-BT: conditions that failed at the last tick, in the order ticked.
    std::vector<std::size_t> m_failed;
    //! PA-BT: the node running each action in the tree.
    std::vector<bt::Node const*> m_acting;
    //! PA-BT: objects and constants by PDDL name, with their type.
    std::map<std::string, std::string, std::less<>> m_typed;
    //! PA-BT: predicates no action changes.
    std::set<std::string, std::less<>> m_static;
};

} // namespace robotik
