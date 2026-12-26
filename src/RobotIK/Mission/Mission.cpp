// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

#include "CameraFeed.hpp"
#include "MethodRunner.hpp"
#include "MissionQueries.hpp"
#include "StandardSkills.hpp"
#include "Supervisor.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#define WORLD_MODEL_GATE_M 0.10

namespace robotik
{

// -----------------------------------------------------------------------------
Mission::Mission(RobotTeam& p_team,
                 MissionSpec p_spec,
                 std::vector<PlanningEntity> p_entities,
                 std::string p_cell_id)
    : m_team(p_team),
      m_spec(std::move(p_spec)),
      m_entities(std::move(p_entities)),
      m_cell_id(std::move(p_cell_id)),
      m_cameras(std::make_unique<CameraFeed>()),
      m_scheduler(std::make_unique<SkillScheduler>(m_team.getResources())),
      m_factory(std::make_unique<bt::NodeFactory>())
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_team.runtimes())
    {
        robot->setLocalization(m_spec.localization);
    }
    m_team.setStartOfDay(m_spec.start_of_day);
    if (!(m_spec.controller.decision_period.value() >= 0.0) ||
        !std::isfinite(m_spec.controller.decision_period.value()))
    {
        throw std::invalid_argument("Mission: the decision period must be "
                                    "zero or positive, and finite");
    }
    m_queries = missionQueries(*this);
    m_robots = m_team.robots();
    m_cell_context.team = m_robots;
    m_cell_context.devices = &m_team.getDevices().robot();
    m_cell_context.id = m_cell_id;
    m_cell_context.belief_frame = m_spec.perception.frame;
    for (std::unique_ptr<RobotRuntime> const& robot : m_team.runtimes())
    {
        m_contexts.push_back(RobotContext{ m_cell_context, robot->robot() });
    }
    if (m_contexts.empty())
    {
        // A cell without robot (a station of sensors): the scenario logic
        // acts once per step with the devices of the cell, a robot without
        // joints. It is not in the team: no skill drives it.
        m_contexts.push_back(
            RobotContext{ m_cell_context, m_team.getDevices().robot() });
    }
    m_cameras->connect(m_team);
    m_runner = std::make_unique<MethodRunner>(
        MethodRunner::Parts{ .spec = m_spec,
                             .entities = m_entities,
                             .planning = m_planning,
                             .context = m_cell_context,
                             .factory = *m_factory,
                             .skills = *m_scheduler,
                             .clock = treeClock() });
    if (m_spec.role)
    {
        if (!m_spec.controller.planner ||
            !m_spec.controller.planner->goal.empty() ||
            !m_spec.controller.planner->goal_pddl.empty() ||
            !m_spec.controller.behavior_tree.empty() ||
            m_spec.controller.grafcet)
        {
            throw std::invalid_argument(
                "Mission: a role needs a planner without goal, and no other "
                "controller");
        }
        m_supervisor = std::make_unique<Supervisor>(
            *this, *m_runner, *m_spec.role, *m_spec.controller.planner);
    }
    if (m_spec.dialog)
    {
        m_dialog = std::make_unique<MissionDialog>(*m_spec.dialog);
    }
}

Mission::~Mission() = default;

// -----------------------------------------------------------------------------
void Mission::start()
{
    if (m_started)
    {
        return;
    }
    m_started = true;
    m_team.activate();
    if (m_gate)
    {
        m_beliefs.setGate(Length(WORLD_MODEL_GATE_M));
    }
    if (m_spec.perception.tracking)
    {
        m_beliefs.setTracking(*m_spec.perception.tracking);
    }
    addStandardSkills(*m_scheduler, m_team);
    registerSkills(*m_factory, *m_scheduler);
    m_runner->prepare();
    // With a dialog, a planner without goal waits for the first request.
    if (m_spec.controller.planner &&
        (!m_spec.controller.planner->goal.empty() ||
         !m_spec.controller.planner->goal_pddl.empty()))
    {
        achieve(*m_spec.controller.planner);
    }
    if (m_supervisor)
    {
        m_supervisor->check();
    }
    if (m_spec.controller.grafcet)
    {
        m_runner->runGrafcet(m_runner->makeGrafcet(*m_spec.controller.grafcet));
    }
    if (m_dialog)
    {
        m_dialog->start(*this);
    }
    started();
    reset();
}

// -----------------------------------------------------------------------------
MissionDialog& Mission::dialog()
{
    if (!m_dialog)
    {
        throw std::logic_error("Mission::dialog: the mission has no "
                               "dialog: section");
    }
    return *m_dialog;
}

// -----------------------------------------------------------------------------
void Mission::resetRobots(Seed /*p_seed*/)
{
    m_team.reset();
}

// -----------------------------------------------------------------------------
void Mission::reset(Seed p_seed)
{
    m_seed = p_seed;
    m_controller_stopped = false;
    m_ticked = false;
    m_last_tick = Seconds{};
    m_last_decision = Seconds{};
    m_stalled_steps = 0U;

    m_team.getResources().restoreAll();
    m_scheduler->reset();
    m_cameras->reset();
    resetRobots(p_seed);
    m_beliefs.clear();

    m_status = Status::IDLE;
    if (!m_spec.controller.behavior_tree.empty())
    {
        m_runner->runTree(m_runner->makeTree(m_spec.controller.behavior_tree,
                                             m_spec.controller.arguments,
                                             true));
    }
    if (m_dialog)
    {
        // Back to the planner of the mission: no request yet.
        m_dialog->reset();
        if (m_dialog->m_start)
        {
            PlannerSpec const& start = *m_dialog->m_start;
            if (start.goal.empty() && start.goal_pddl.empty())
            {
                m_runner->drop();
                m_spec.controller.planner = start;
            }
            else
            {
                achieve(start);
            }
        }
    }
    if (m_supervisor)
    {
        m_runner->drop();
        m_supervisor->reset();
    }
    m_runner->reset(p_seed);
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus Mission::step(Seconds p_dt)
{
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument("Mission::step: dt must be positive "
                                    "and finite");
    }
    start();
    // Three rhythms. The decisions (tree, planner, role) say which skill runs,
    // once per decision period. The skills move the robots: at each step,
    // so that a slow decision does not make a jerky move. The motors follow
    // at each step too, or faster in a thread of their own (MotorThread).
    //
    // Each side gets the time measured since its last tick: the asked dt in
    // a simulation, the true one on hardware. A clock that did not move skips
    // the tick. One thread, one clock: a run stays the same from one time to
    // the next.
    Seconds const before = m_team.time();
    Seconds const elapsed = m_ticked ? before - m_last_tick : p_dt;
    bool const stalled = !(elapsed.value() > 0.0);
    // Half a step of margin: a period of five steps stays five steps when
    // the sum of the steps rounds below it.
    Seconds const waited = m_ticked ? before - m_last_decision : p_dt;
    bool const due =
        !m_ticked ||
        waited.value() >=
            m_spec.controller.decision_period.value() - 0.5 * p_dt.value();
    if (stalled)
    {
        ++m_stalled_steps;
    }
    if (!m_suspended && !stalled)
    {
        beforeDecide(before, elapsed);
        if (due)
        {
            setTime(before, waited);
            if (m_supervisor && !m_controller_stopped)
            {
                m_supervisor->decide();
                // Without anybody to serve, the run ends with the last goal. A
                // robot that keeps something true never ends.
                Agenda const& agenda = m_supervisor->getAgenda();
                m_status =
                    m_dialog || !m_spec.role->keep.empty() || !agenda.isDone()
                        ? Status::RUNNING
                    : agenda.countFailed() > 0U ? Status::FAILURE
                                                : Status::SUCCESS;
            }
            else if (!m_controller_stopped && !m_runner->isPaused() &&
                     !m_runner->isEmpty())
            {
                bool const planned = m_runner->getPlan() != nullptr;
                m_status = m_runner->tick();
                if (planned && m_dialog &&
                    (m_status == Status::SUCCESS ||
                     m_status == Status::FAILURE))
                {
                    // A request ended; the robot waits for the next one.
                    Status const ended =
                        std::exchange(m_status, Status::RUNNING);
                    m_runner->drop();
                    m_dialog->ended(*this, ended);
                }
            }
        }
        setTime(before, elapsed);
        m_scheduler->update(m_cell_context, m_contexts);
    }
    if (!stalled)
    {
        m_ticked = true;
        m_last_tick = before;
        m_last_decision = due ? before : m_last_decision;
    }

    RobotRuntime::StepStatus const moved = m_team.step(p_dt);
    m_cameras->process(m_perception, m_cell_context, m_beliefs);
    afterMove();
    if (m_suspended)
    {
        return moved;
    }
    // The microphones hear (a driver, or the story of a simulation), then
    // the dialog answers.
    beforeListen(p_dt);
    if (m_dialog)
    {
        m_dialog->step(*this);
    }
    afterStep(p_dt, m_team.time() - before);
    return moved;
}

// -----------------------------------------------------------------------------
bool Mission::hasController() const
{
    return !m_runner->isEmpty() || m_dialog != nullptr ||
           m_supervisor != nullptr;
}

// -----------------------------------------------------------------------------
Camera const* Mission::getDetectionCamera() const
{
    return m_cameras->getLast();
}

// -----------------------------------------------------------------------------
Agenda* Mission::getAgenda()
{
    return m_supervisor ? &m_supervisor->getAgenda() : nullptr;
}

// -----------------------------------------------------------------------------
Agenda const* Mission::getAgenda() const
{
    return m_supervisor ? &std::as_const(*m_supervisor).getAgenda() : nullptr;
}

// -----------------------------------------------------------------------------
std::span<Attempt const> Mission::getAttempts() const
{
    return m_supervisor ? std::span<Attempt const>(m_supervisor->getAttempts())
                        : std::span<Attempt const>();
}

// -----------------------------------------------------------------------------
std::optional<double>
Mission::requireQuery(std::string_view p_name,
                      std::vector<std::string> const& p_args) const
{
    for (ConditionQuery const& query : m_queries)
    {
        if (query.name != p_name)
        {
            continue;
        }
        if (p_args.size() < query.min_args || p_args.size() > query.max_args)
        {
            throw std::invalid_argument(
                "(" + query.name + " ...) takes " +
                std::to_string(query.min_args) +
                (query.min_args == query.max_args
                     ? ""
                     : " to " + std::to_string(query.max_args)) +
                " argument(s)");
        }
        return query.answer(p_args);
    }
    throw std::invalid_argument("the mission has no query '" +
                                std::string(p_name) + "'");
}

// -----------------------------------------------------------------------------
void Mission::achieve(PlannerSpec p_spec)
{
    if (!m_spec.controller.behavior_tree.empty())
    {
        throw std::runtime_error("achieve: the controller is a behavior tree; "
                                 "give a tree or a goal, "
                                 "not both");
    }
    if (m_runner->getGrafcet() != nullptr)
    {
        throw std::runtime_error("achieve: the controller is a GRAFCET; "
                                 "give a GRAFCET or a goal, not both");
    }
    // Made first: a wrong goal leaves the one in progress.
    m_runner->runPlan(m_runner->makePlan(p_spec));
    m_runner->resume();
    m_spec.controller.planner = std::move(p_spec);
    m_status = Status::IDLE;
    m_controller_stopped = false;
}

// -----------------------------------------------------------------------------
Result<GoalId> Mission::submit(std::vector<Literal> p_goal,
                               std::string p_speaker)
{
    if (!m_supervisor)
    {
        return failure("submit: the mission has no role (mission:); without "
                       "one, use achieve");
    }
    if (p_goal.empty())
    {
        return failure("submit: no goal");
    }
    for (Literal& literal : p_goal)
    {
        std::ranges::transform(
            literal.atom.args, literal.atom.args.begin(), lowerCase);
        if (std::ranges::any_of(literal.atom.args,
                                [](std::string const& p_arg)
                                { return p_arg.starts_with('?'); }))
        {
            return failure("submit: " + toString(literal) +
                           ": name the objects, not a variable");
        }
        if (Result<void> const fits = getKnowledge()->check(literal); !fits)
        {
            return failure("submit: " + toString(literal) + ": " +
                           fits.error());
        }
    }
    std::optional<GoalId> const id = getAgenda()->add(
        { .goal = std::move(p_goal), .speaker = std::move(p_speaker) });
    if (!id)
    {
        return failure("submit: too many goals wait");
    }
    return *id;
}

// -----------------------------------------------------------------------------
Result<GoalId> Mission::submit(std::string_view p_goal)
{
    Literal goal;
    ROBOTIK_TRY_ASSIGN(goal, parsePattern(p_goal));
    return submit(std::vector<Literal>{ std::move(goal) });
}

// -----------------------------------------------------------------------------
bool Mission::cancel(GoalId p_goal)
{
    Agenda* const agenda = getAgenda();
    return agenda != nullptr && agenda->cancel(p_goal);
}

// -----------------------------------------------------------------------------
std::optional<GoalState> Mission::getGoalState(GoalId p_goal) const
{
    Agenda const* const agenda = getAgenda();
    return agenda == nullptr ? std::nullopt : agenda->getState(p_goal);
}

// -----------------------------------------------------------------------------
Knowledge const* Mission::getKnowledge() const
{
    return m_runner->getKnowledge();
}

// -----------------------------------------------------------------------------
Result<Truth> Mission::evaluate(std::string_view p_literal) const
{
    Literal literal;
    ROBOTIK_TRY_ASSIGN(literal, parseLiteral(p_literal));
    Knowledge const* const knowledge = getKnowledge();
    if (knowledge == nullptr)
    {
        return failure("evaluate: the mission has no planner, so no domain");
    }
    if (Result<void> const fits = knowledge->check(literal); !fits)
    {
        return failure(toString(literal) + ": " + fits.error());
    }
    return knowledge->evaluate(literal, m_cell_context);
}

// -----------------------------------------------------------------------------
void Mission::pauseController()
{
    m_runner->pause();
    if (m_dialog && !m_supervisor && m_runner->getPlan() != nullptr)
    {
        // A person asked for this goal and wants it no more: the next
        // request does not start it again.
        m_runner->drop();
    }
}

// -----------------------------------------------------------------------------
void Mission::resumeController()
{
    m_runner->resume();
}

// -----------------------------------------------------------------------------
PlanExecutor* Mission::planner()
{
    return m_runner->getPlan();
}

// -----------------------------------------------------------------------------
PlanExecutor const* Mission::planner() const
{
    return m_runner->getPlan();
}

// -----------------------------------------------------------------------------
GrafcetController* Mission::grafcet()
{
    return m_runner->getGrafcet();
}

// -----------------------------------------------------------------------------
GrafcetController const* Mission::grafcet() const
{
    return m_runner->getGrafcet();
}

// -----------------------------------------------------------------------------
void Mission::learn(ToldFact p_fact)
{
    bool const known = m_supervisor && m_supervisor->isKnown(p_fact);
    for (AskRule const& rule : m_planning.getAsked())
    {
        if (rule.predicate == p_fact.predicate && rule.revise)
        {
            rule.revise(m_beliefs, p_fact.args);
        }
    }
    m_beliefs.learn(p_fact);
    if (m_supervisor)
    {
        m_supervisor->learnt(p_fact, known);
    }
}

// -----------------------------------------------------------------------------
//! A run has a limit >= 0 and steps of dt > 0, both finite: otherwise the
//! clock never reaches the end and the loop never stops.
static void checkRun(Seconds p_limit, Seconds p_dt)
{
    if (!(p_limit.value() >= 0.0) || !std::isfinite(p_limit.value()) ||
        !(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument(
            "Mission::run: the limit must be >= 0 and dt > 0, both finite");
    }
}

// -----------------------------------------------------------------------------
SkillState Mission::run(SkillId p_skill, Seconds p_limit, Seconds p_dt)
{
    checkRun(p_limit, p_dt);
    start();
    m_scheduler->request(p_skill);
    Seconds const end = m_team.time() + p_limit;
    for (;;)
    {
        SkillState const state = m_scheduler->state(p_skill);
        bool const over = state == SkillState::Succeeded ||
                          state == SkillState::Failed ||
                          state == SkillState::Cancelled;
        if (over || m_team.time() >= end)
        {
            return state;
        }
        step(p_dt);
    }
}

// -----------------------------------------------------------------------------
Status Mission::run(Seconds p_limit, Seconds p_dt)
{
    checkRun(p_limit, p_dt);
    start();
    Seconds const end = m_team.time() + p_limit;
    while (m_status != Status::SUCCESS && m_status != Status::FAILURE &&
           m_team.time() < end)
    {
        step(p_dt);
    }
    return m_status;
}

// -----------------------------------------------------------------------------
void Mission::setTime(Seconds p_time, Seconds p_dt)
{
    // The hour of the same instant as p_time (the clock may be ahead).
    Seconds const hour =
        Seconds(std::fmod(m_team.getTimeOfDay().value() -
                              (m_team.time() - p_time).value() + Clock::DAY_S,
                          Clock::DAY_S));
    m_cell_context.time = p_time;
    m_cell_context.time_of_day = hour;
    m_cell_context.dt = p_dt;
    for (RobotContext& context : m_contexts)
    {
        context.time = p_time;
        context.time_of_day = hour;
        context.dt = p_dt;
    }
}

// -----------------------------------------------------------------------------
RobotContext& Mission::requireContext(std::string_view p_id)
{
    if (p_id.empty())
    {
        // The only robot: the team refuses an implicit one among several.
        p_id = m_team.robot().getId();
    }
    for (RobotContext& context : m_contexts)
    {
        if (context.robot.getId() == p_id)
        {
            return context;
        }
    }
    throw std::invalid_argument("The team has no robot '" + std::string(p_id) +
                                "'");
}

// -----------------------------------------------------------------------------
bt::NodeFactory& Mission::factory()
{
    return *m_factory;
}

// -----------------------------------------------------------------------------
bt::Tree const* Mission::tree() const
{
    return m_runner->getTree();
}

// -----------------------------------------------------------------------------
TreeClock Mission::treeClock() const
{
    // Timeout, Delay, Wait and Cooldown read the clock of the mission: in a
    // simulation they follow pause, speed and the step, and a run is
    // reproducible.
    return [this]
    {
        std::chrono::duration<double> const elapsed(m_team.time().value());
        return std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                elapsed));
    };
}

// -----------------------------------------------------------------------------
void Mission::measure(Metrics& p_metrics) const
{
    Metrics& metrics = p_metrics;
    metrics.clear();
    metrics.set("time", m_team.time().value());
    metrics.set("time_of_day", m_team.getTimeOfDay().value());
    metrics.set("controller.success", m_status == Status::SUCCESS ? 1.0 : 0.0);
    for (RobotRuntime const* runtime : std::as_const(m_team).runtimes())
    {
        if (runtime->robot().getJoints().countJoints() == 0U)
        {
            continue;
        }
        MotionMeter const& meter = runtime->getMotionMeter();
        std::string const prefix = "motion." + runtime->robot().getId() + ".";
        metrics.set(prefix + "max_acceleration", meter.getMaxAcceleration());
        metrics.set(prefix + "max_jerk", meter.getMaxJerk());
        metrics.set(prefix + "max_tracking_error", meter.getMaxTrackingError());
    }
    m_runner->measure(metrics);
    if (m_supervisor)
    {
        m_supervisor->measure(metrics);
    }
    if (m_beliefs.getTracking())
    {
        Beliefs::Counts const& counts = m_beliefs.getCounts();
        metrics.set("track.reacquisitions",
                    static_cast<double>(counts.reacquisitions));
        metrics.set("track.losses", static_cast<double>(counts.losses));
        metrics.set("track.refused", static_cast<double>(counts.refused));
    }
}

// -----------------------------------------------------------------------------
ConditionVocabulary Mission::vocabulary() const
{
    ConditionVocabulary vocabulary;
    Metrics const table = metrics();
    vocabulary.metrics.assign(table.names().begin(), table.names().end());
    vocabulary.queries.insert(
        vocabulary.queries.end(), m_queries.begin(), m_queries.end());
    return vocabulary;
}

// -----------------------------------------------------------------------------
Pose beliefFrame(Mission const& p_mission)
{
    RobotTeam const& team = p_mission.team();
    return team.runtimes().size() == 1U &&
                   isInBaseFrame(p_mission.getCellContext())
               ? team.robot().getBase().pose
               : Pose{ Vector3::ZERO, Quaternion{} };
}

} // namespace robotik
