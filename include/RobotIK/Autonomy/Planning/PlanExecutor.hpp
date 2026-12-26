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
//! - Expects: observers and bindings for the whole domain.
//! - Errors: a domain, goal or binding that does not fit throws
//!   @c std::runtime_error listing every problem, when the cell is built.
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
#include <limits>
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
//! An entity of the world, as the planner sees it: its id and its kind.
//! The mission makes them from the world; the planner does not see the
//! world itself.
//!
//! @code
//! std::vector<robotik::PlanningEntity> const entities = {
//!     { "red_cube", "cube" }, { "box", "container" }, { "arm", "" } };
//! @endcode
// ****************************************************************************
struct PlanningEntity
{
    //! Entity id, as in the world file.
    std::string id;
    //! Its kind: a PDDL type of the domain; empty for an entity the planner
    //! does not name.
    std::string kind;
    //! Words people use for it ("the bin"), for the dialog; may be empty.
    std::vector<std::string> words{};
};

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
//! Drives a @ref PlannerSpec goal through the skills of a robot.
//!
//! A written behavior tree fixes the order of skills. A planner instead chooses
//! actions from a goal and the current estimates. The executor turns that plan
//! into a tree and runs independent steps together. If a skill fails or an
//! expected result is missing, it can plan again after a delay. The number of
//! attempts is limited. An action result counts only if it was observed after
//! that action started.
//!
//! The mission uses this executor for a scenario @c planner block or @ref
//! Mission::achieve. It updates the executor instead of a fixed behavior tree.
//! Planning reads the robot estimates. Step order depends on the facts read and
//! changed at each action start and end. A @c forall can therefore add
//! unnecessary waits. The @c pabt method reads only plain preconditions. See
//! doc/concepts/08-pddl-planner.md, "Limits".
//!
//! @code
//! std::vector<robotik::PlanningEntity> const entities = {
//!     { "red_cube", "cube" }, { "box", "container" } };
//! robotik::PlanExecutor executor(goal, entities, domain, "pick", factory,
//!                                skills);
//! executor.reset(robotik::Seed(42));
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
    //! Loads the domain and checks that the domain, the world, the scenario
    //! and the scenario logic agree (see @ref PlanningDomain).
    //! @param p_spec Goal and settings of the planner.
    //! @param p_entities Entities of the world: those with a @c kind are the
    //!   objects of the problem.
    //! @param p_domain Observers and bindings of the scenario logic.
    //! @param p_name Name of the PDDL problem (the scenario id).
    //! @param p_factory Holds the skill nodes; the executor adds its own.
    //!   It and @p_skills must outlive the executor.
    //! @param p_skills Scheduler running the skills of the plan.
    //! The planner is Kairos.
    //! @throws std::runtime_error listing every problem found.
    // -------------------------------------------------------------------------
    PlanExecutor(PlannerSpec p_spec,
                 std::vector<PlanningEntity> const& p_entities,
                 PlanningDomain const& p_domain,
                 std::string const& p_name,
                 bt::NodeFactory& p_factory,
                 SkillScheduler& p_skills);

    // -------------------------------------------------------------------------
    //! Same, with another planner: the one a mission keeps from one goal to
    //! the next, or the mock of a test. PlanningEngine.hpp is private to the
    //! core and its tests.
    //! @param p_engine Planner, not null; one executor uses it at a time.
    //! @param p_rules Rules already read (@ref openRuleBook); null: the
    //!   executor reads @ref PlannerSpec::rules itself.
    // -------------------------------------------------------------------------
    PlanExecutor(PlannerSpec p_spec,
                 std::vector<PlanningEntity> const& p_entities,
                 PlanningDomain const& p_domain,
                 std::string const& p_name,
                 bt::NodeFactory& p_factory,
                 SkillScheduler& p_skills,
                 std::shared_ptr<PlanningEngine> p_engine,
                 std::shared_ptr<RuleBook> p_rules = {});

    //! Stops the search and the skills of the plan (@ref cancel).
    ~PlanExecutor();

    // -------------------------------------------------------------------------
    //! Sets the age after which a belief is unknown to the planner: an
    //! observer naming an object seen longer ago answers @c Unknown.
    //! @param p_age Largest age; infinite by default.
    // -------------------------------------------------------------------------
    void maxAge(Seconds p_age)
    {
        m_max_age = p_age;
        m_knowledge->setMaxAge(p_age);
    }

    // -------------------------------------------------------------------------
    //! Sets the clock of the trees built from the plans (the simulated
    //! time): their timed nodes then follow it.
    //! @param p_clock Clock function; empty: the time of the context given
    //!   to the last @ref tick. The wall clock is never used: a plan run is
    //!   reproducible.
    // -------------------------------------------------------------------------
    void clock(TreeClock p_clock)
    {
        m_clock = std::move(p_clock);
    }

    // -------------------------------------------------------------------------
    //! New episode: forgets the plans; the next tick plans.
    //! @param p_seed Seed of the episode, given to the planner.
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    // -------------------------------------------------------------------------
    //! Plans when due, then ticks the plan.
    //! @param p_context Robot API and beliefs of this tick.
    //! @return @c RUNNING, or @c SUCCESS / @c FAILURE once the run is over.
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
    //! skills this plan started, not those of others. The next tick plans
    //! again; use it before giving the robot another goal.
    // -------------------------------------------------------------------------
    void cancel();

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

    // -------------------------------------------------------------------------
    //! @param p_context Robot API and beliefs.
    //! @return Every atom with an observer, read now on the beliefs.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ObservedAtom>
    observe(CellContext const& p_context) const;

    // --- Introspection ------------------------------------------------------

    // -------------------------------------------------------------------------
    //! What the robot believes of a fact now, as the planner reads it: the
    //! observer of its predicate, else what persons told and the facts of
    //! the scenario.
    //! @param p_atom Its arguments in lower case (PDDL names).
    //! @param p_context Beliefs and time.
    //! @return @c Unknown for a belief too old, or a predicate that is not
    //!   in the domain.
    // -------------------------------------------------------------------------
    [[nodiscard]] Truth evaluate(Atom const& p_atom,
                                 CellContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! @param p_names PDDL object names.
    //! @return The entity ids; an unknown name is kept.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string>
    ids(std::vector<std::string> const& p_names) const;

    //! @return Goal and settings of the planner.
    [[nodiscard]] PlannerSpec const& spec() const
    {
        return m_spec;
    }

    //! @return What RobotIK read of the domain.
    [[nodiscard]] DomainSchema const& schema() const
    {
        return m_knowledge->getSchema();
    }

    //! @return Text of the domain file.
    [[nodiscard]] std::string const& domain() const
    {
        return m_domain_text;
    }

    //! @return Objects of the problem.
    [[nodiscard]] std::vector<PlanningObject> const& objects() const
    {
        return m_knowledge->getObjects();
    }

    //! @return The rules of a file, or null; to share with the next goal.
    [[nodiscard]] std::shared_ptr<RuleBook> const& getRules() const
    {
        return m_rules;
    }

    //! @return What the robot believes, as facts of the domain.
    [[nodiscard]] Knowledge const& getKnowledge() const
    {
        return *m_knowledge;
    }

    //! @return Every call to the planner since the reset.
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
    //! @return Steps each step of the current plan waits for before it
    //!   starts (their end, or their start in a temporal plan). A chain when
    //!   the plan runs step by step.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::vector<std::size_t>> const& after() const
    {
        return m_after;
    }

    //! @return True when step @p_step has started and is not over: several
    //!   at once when the plan runs steps together.
    [[nodiscard]] bool running(std::size_t p_step) const;

    //! @return Events each step waits for before it starts and before it
    //!   ends (see PlanGraph.hpp).
    [[nodiscard]] std::vector<StepOrder> const& order() const
    {
        return m_order;
    }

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

    //! @return Number of replans since the reset.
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

    //! Reads the domain and checks it against the world and the scenario logic.
    void load(std::vector<PlanningEntity> const& p_entities,
              PlanningDomain const& p_domain);
    //! Asks for a plan, and compiles it once it is there.
    void plan(CellContext const& p_context, std::string p_cause);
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
    //! Uses an answer of the planner: compiles the plan, or tries again.
    void accept(CellContext const& p_context, PlanningRecord p_record);
    //! Orders the steps and builds the behavior tree of the plan.
    void compile();
    //! PA-BT: builds the behavior tree of @ref m_backchain.
    void compileBackchain(CellContext const& p_context, std::string p_cause);
    //! PA-BT: puts the actions that make true the first condition that
    //! failed at the last tick under it. @return False when none can be.
    [[nodiscard]] bool grow(CellContext const& p_context);
    //! PA-BT tree node: SUCCESS when condition @p_condition holds.
    [[nodiscard]] bt::Status condition(std::size_t p_condition,
                                       CellContext const& p_context);
    //! PA-BT: true while action @p_action runs in the tree.
    [[nodiscard]] bool acting(std::size_t p_action) const;
    //! Ends the episode in @ref PlanState::Failed.
    void fail(std::string p_why, PlanFailure p_failure);
    //! Waits replan.delay then plans again, or fails when no replan is left.
    void retry(CellContext const& p_context,
               std::string p_cause,
               PlanFailure p_failure = PlanFailure::Step);
    //! Tree node: SUCCESS when no plain precondition of @p_step is false.
    [[nodiscard]] bt::Status mayStart(std::size_t p_step,
                                      CellContext const& p_context);
    //! Tree node: SUCCESS when the effects of @p_step hold (or verify is off).
    [[nodiscard]] bt::Status check(std::size_t p_step,
                                   CellContext const& p_context);
    //! Tree node: SUCCESS when every effect of @p_step already holds.
    [[nodiscard]] bt::Status skip(std::size_t p_step,
                                  CellContext const& p_context);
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
    //! These literals of an action, with the arguments of @p_step (PDDL
    //! names).
    [[nodiscard]] static std::vector<Literal>
    ground(GroundAction const& p_step,
           ActionSchema const& p_action,
           std::vector<Literal> const& p_literals);
    //! Plain effects of a step, as ground literals (PDDL names);
    //! @p_partial tells that some effects cannot be checked.
    [[nodiscard]] std::vector<Literal> effects(std::size_t p_step,
                                               bool& p_partial) const;
    //! True when the atom is known and every belief it names was observed
    //! at or after @p_since (the @c observed check).
    [[nodiscard]] bool seenSince(Atom const& p_atom,
                                 CellContext const& p_context,
                                 Seconds p_since) const;
    //! Empty when the goal holds; else which goal literal is false.
    [[nodiscard]] std::string goalReached(CellContext const& p_context) const;
    //! Explains why the tree failed: the step and its failed skill.
    [[nodiscard]] std::string stepFailure() const;
    //! PDDL problem from observed atoms, facts, objects and goal.
    [[nodiscard]] std::string
    problemOf(std::vector<ObservedAtom> const& p_observed,
              Beliefs const& p_beliefs) const;

private:

    //! Goal and settings of the planner.
    PlannerSpec m_spec;
    //! Name of the PDDL problem.
    std::string m_name;
    //! Observers and bindings of the scenario logic.
    PlanningDomain const& m_domain;
    //! Factory of the tree nodes.
    bt::NodeFactory& m_factory;
    //! Scheduler running the skills.
    SkillScheduler& m_skills;
    //! The planner.
    std::shared_ptr<PlanningEngine> m_engine;

    //! Text of the domain file.
    std::string m_domain_text;
    //! Rules of a file, or null.
    std::shared_ptr<RuleBook> m_rules;
    //! Predicates, objects and their values; set by @ref load.
    std::optional<Knowledge> m_knowledge;

    //! Seed of the episode.
    std::uint64_t m_seed = 0U;
    //! Where the executor is in the episode.
    PlanState m_state = PlanState::Planning;
    //! Simulated time to plan again, in @ref PlanState::Waiting.
    Seconds m_resume{};
    //! Replans since the reset.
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
    //! Steps each step waits for before it starts.
    std::vector<std::vector<std::size_t>> m_after;
    //! Partial order of the plan.
    std::vector<StepOrder> m_order;
    //! The start of each step happened.
    std::vector<bool> m_started;
    //! Simulated time each step started.
    std::vector<Seconds> m_start_times;
    //! A belief older than this is unknown (see @ref maxAge).
    Seconds m_max_age{ std::numeric_limits<double>::infinity() };
    //! Set by a failed check: why the tree failed.
    std::string m_check_failure;
    //! Context of the tick in progress, for the check nodes.
    CellContext const* m_context = nullptr;
    //! Blackboard of the tree (step parameters).
    std::shared_ptr<bt::Blackboard> m_blackboard;
    //! Tree of the current plan.
    std::unique_ptr<bt::Tree> m_tree;
    //! Clock given to the trees; empty: @ref m_now.
    TreeClock m_clock;
    //! Time of the context of the last tick.
    Seconds m_now{};
    //! @return @ref m_clock, or a clock reading @ref m_now.
    [[nodiscard]] TreeClock treeClock() const;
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

// ----------------------------------------------------------------------------
//! Reads the files of @ref PlannerSpec::rules and checks them against the
//! domain: a rule defines a predicate that has no observer, with its number
//! of arguments.
//! @param p_spec Its @c rules, not empty.
//! @param p_schema The domain.
//! @param p_domain Observers and C++ rules of the logic.
//! @return The rules, shared by the goals of a mission, or what is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::shared_ptr<RuleBook>>
openRuleBook(PlannerSpec const& p_spec,
             DomainSchema const& p_schema,
             PlanningDomain const& p_domain);

} // namespace robotik
