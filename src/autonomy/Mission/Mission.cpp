// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Mission/MissionLogic.hpp"

#include "CameraFeed.hpp"
#include "MethodRunner.hpp"
#include "MissionQueries.hpp"
#include "StandardSkills.hpp"
#include "Supervisor.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Motion/LinePlanner.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "autonomy/BeliefQueries.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

static constexpr double WORLD_MODEL_GATE_M = 0.10;

namespace robotik
{

// -----------------------------------------------------------------------------
Mission::Mission(RoboticCell& p_cell,
                 MissionSpec p_spec,
                 std::vector<PlanningEntity> p_entities,
                 std::string p_cell_id)
    : m_cell(p_cell),
      m_spec(std::move(p_spec)),
      m_entities(std::move(p_entities)),
      m_cell_id(std::move(p_cell_id)),
      m_cameras(std::make_unique<CameraFeed>()),
      m_scheduler(std::make_unique<SkillScheduler>(m_cell.resources())),
      m_factory(std::make_unique<bt::NodeFactory>())
{
    // A skill without a robot drives the only one; with several, it names it.
    m_scheduler->useRobots(
        [this](std::string const& p_name) -> Robot const*
        {
            if (!p_name.empty())
            {
                return m_cell.findRobot(p_name);
            }
            auto const& robots = m_cell.runtimes();
            return robots.size() == 1U ? &robots.front()->robot() : nullptr;
        });
    if (!(m_spec.controller.decision_period.value() >= 0.0) ||
        !std::isfinite(m_spec.controller.decision_period.value()))
    {
        throw std::invalid_argument("Mission: the decision period must be "
                                    "zero or positive, and finite");
    }
    m_queries = missionQueries(*this);
    m_robots = m_cell.robots();
    m_cell_context.robots = m_robots;
    m_cell_context.devices = &m_cell.devices().robot();
    m_cell_context.id = m_cell_id;
    m_cell_context.belief_frame = m_spec.perception.frame;
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        m_contexts.push_back(RobotContext{ m_cell_context, robot->robot() });
    }
    if (m_contexts.empty())
    {
        // A cell without robot (a station of sensors): the scenario logic
        // acts once per step with the devices of the cell, a robot without
        // joints. It is not in the cell: no skill drives it.
        m_contexts.push_back(
            RobotContext{ m_cell_context, m_cell.devices().robot() });
    }
    m_runner = std::make_unique<MethodRunner>(
        MethodRunner::Parts{ .spec = m_spec,
                             .planning = m_planning,
                             .context = m_cell_context,
                             .factory = *m_factory,
                             .skills = *m_scheduler,
                             .clock = treeClock() });
    if (hasGoals(m_spec))
    {
        m_supervisor = std::make_unique<Supervisor>(*this, *m_runner);
    }
    else if (RoleSpec const& role = m_spec.role;
             !isEmpty(role.goals) || !role.serve.empty() ||
             !role.keep.empty() || !role.rest.empty() || !role.recipes.empty())
    {
        throw std::invalid_argument(
            "Mission: a role needs a PDDL domain (MissionSpec::knowledge), and "
            "no behavior tree nor GRAFCET in charge");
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
    if (m_start != Start::Done)
    {
        prepare();
        m_start = Start::Failed; // Until the end: a reset builds the tree.
        reset();
        m_start = Start::Done;
    }
}

// -----------------------------------------------------------------------------
void Mission::prepare()
{
    if (m_start == Start::Failed)
    {
        throw std::logic_error("Mission::start: the mission failed to start; "
                               "correct what it said, then build another one");
    }
    m_start = Start::Failed; // Until the end: what follows may throw.
    m_cameras->connect(m_cell);
    auto const& robots = m_cell.runtimes();
    for (std::size_t i = 0; i < robots.size(); ++i)
    {
        Robot const& robot = robots[i]->robot();
        if (!robots[i]->isSimulated() && robot.joints().countJoints() > 0U)
        {
            m_planners.push_back(std::make_unique<LinePlanner>(robot));
            m_contexts[i].planner = m_planners.back().get();
        }
    }
    if (m_gate)
    {
        m_beliefs.setGate(Length(WORLD_MODEL_GATE_M));
    }
    if (m_spec.perception.tracking)
    {
        m_beliefs.setTracking(*m_spec.perception.tracking);
    }
    addStandardSkills(*m_scheduler, m_cell);
    if (!m_spec.knowledge.domain.empty())
    {
        m_knowledge = std::make_unique<Knowledge>(
            m_spec.knowledge, m_entities, m_planning);
        m_knowledge->setMaxAge(m_spec.perception.max_age);
    }
    m_runner->prepare(m_knowledge.get());
    if (m_supervisor)
    {
        m_supervisor->prepare();
    }
    if (m_spec.controller.grafcet)
    {
        m_runner->runGrafcet(m_runner->makeGrafcet(*m_spec.controller.grafcet));
    }
    if (m_dialog)
    {
        m_dialog->start(*this);
    }
    m_start = Start::Done;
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
void Mission::reset(Seed p_seed)
{
    m_seed = p_seed;
    m_controller_stopped = false;
    m_ticked = false;
    m_last_tick = Seconds{};
    m_last_decision = Seconds{};
    m_stalled_steps = 0U;

    m_scheduler->reset();
    m_cameras->reset();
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
        m_dialog->reset();
    }
    if (m_supervisor)
    {
        m_runner->drop();
        m_supervisor->reset();
    }
    m_runner->reset(p_seed);
    if (m_logic != nullptr)
    {
        m_logic->reset(p_seed);
    }
}

// -----------------------------------------------------------------------------
void Mission::update(Seconds p_dt)
{
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument("Mission::update: dt must be positive "
                                    "and finite");
    }
    start();
    decideAt(m_cell.time(), p_dt);
}

// -----------------------------------------------------------------------------
void Mission::decideAt(Seconds p_before, Seconds p_dt)
{
    // Three rhythms. The decisions (tree, planner, role) say which skill runs,
    // once per decision period. The skills move the robots: at each step,
    // so that a slow decision does not make a jerky move. The motors follow
    // at each step too.
    //
    // Each side gets the time measured since its last tick: the asked dt in
    // a simulation, the true one on hardware. A clock that did not move skips
    // the tick. One thread, one clock: a run stays the same from one time to
    // the next.
    Seconds const elapsed = sinceLastTick(p_before, p_dt);
    bool const stalled = !(elapsed.value() > 0.0);
    // Half a step of margin: a period of five steps stays five steps when
    // the sum of the steps rounds below it.
    Seconds const waited = m_ticked ? p_before - m_last_decision : p_dt;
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
        if (due)
        {
            setTime(p_before, waited);
            decide();
        }
        setTime(p_before, elapsed);
        m_scheduler->update(m_cell_context, m_contexts);
    }
    if (!stalled)
    {
        m_ticked = true;
        m_last_tick = p_before;
        m_last_decision = due ? p_before : m_last_decision;
    }
}

// -----------------------------------------------------------------------------
void Mission::afterStep()
{
    processPictures();
    if (m_suspended)
    {
        return;
    }
    listen();
    Seconds const measured = m_cell.time() - m_last_tick;
    act(measured, measured);
    judge();
}

// -----------------------------------------------------------------------------
void Mission::useLogic(MissionLogic& p_logic)
{
    if (m_start != Start::No || m_logic != nullptr)
    {
        throw std::logic_error("Mission::useLogic: give one logic, before the "
                               "mission starts");
    }
    m_logic = &p_logic;
    p_logic.setup(*this);
}

// -----------------------------------------------------------------------------
void Mission::act(Seconds p_dt, Seconds p_measured)
{
    if (m_logic == nullptr || !(p_measured.value() > 0.0))
    {
        return; // Nobody to call, or a clock that did not move.
    }
    // The robot side sees the time after the step, like the outcome, and the
    // duration of that step as the clock measured it.
    setTime(m_cell.time(), p_measured);
    // Each robot acts with its own context: no robot is the default.
    for (RobotContext& context : m_contexts)
    {
        m_logic->act(context, p_dt);
    }
}

// -----------------------------------------------------------------------------
void Mission::judge()
{
    if (m_logic == nullptr || hasController())
    {
        return;
    }
    // A failure of one robot ends the run; a success needs all.
    std::size_t successes = 0U;
    for (RobotContext const& context : m_contexts)
    {
        Status const status = m_logic->status(context);
        if (status == Status::FAILURE)
        {
            m_status = Status::FAILURE;
            return;
        }
        successes += status == Status::SUCCESS ? 1U : 0U;
    }
    if (successes == m_contexts.size())
    {
        m_status = Status::SUCCESS;
    }
}

// -----------------------------------------------------------------------------
void Mission::processPictures()
{
    m_cameras->process(m_cell_context, m_beliefs);
}

// -----------------------------------------------------------------------------
void Mission::listen()
{
    if (m_dialog)
    {
        m_dialog->step(*this);
        if (m_supervisor)
        {
            m_supervisor->watchQuestion();
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::decide()
{
    if (m_controller_stopped)
    {
        return;
    }
    if (m_supervisor)
    {
        m_status = m_supervisor->decide();
    }
    else if (!m_runner->isPaused() && !m_runner->isEmpty())
    {
        m_status = m_runner->tick();
    }
}

// -----------------------------------------------------------------------------
bool Mission::hasController() const
{
    return !m_runner->isEmpty() || m_dialog != nullptr ||
           m_supervisor != nullptr;
}

// -----------------------------------------------------------------------------
PerceptionPipeline& Mission::perception()
{
    return m_cameras->detectors();
}

// -----------------------------------------------------------------------------
PerceptionPipeline const& Mission::perception() const
{
    return std::as_const(*m_cameras).detectors();
}

// -----------------------------------------------------------------------------
PerceptionPipeline& Mission::perception(std::string_view p_camera)
{
    if (m_start != Start::No)
    {
        throw std::logic_error("Mission::perception: give the detectors of a "
                               "camera before the mission starts");
    }
    return m_cameras->detectors(p_camera);
}

// -----------------------------------------------------------------------------
Detections const* Mission::findDetections(Camera const& p_camera) const
{
    return m_cameras->find(p_camera);
}

// -----------------------------------------------------------------------------
Diagnostics Mission::diagnostics() const
{
    Diagnostics now;
    if (m_supervisor)
    {
        now.agenda = &m_supervisor->agenda();
        now.attempts = m_supervisor->attempts();
    }
    now.planner = m_runner->planner();
    now.grafcet = m_runner->grafcet();
    now.tree = m_runner->tree();
    now.detection_camera = m_cameras->last();
    now.stalled_steps = m_stalled_steps;
    return now;
}

// -----------------------------------------------------------------------------
std::optional<double>
Mission::requireQuery(std::string_view p_name,
                      std::vector<std::string> const& p_args) const
{
    return askQuery(m_queries, p_name, p_args);
}

// -----------------------------------------------------------------------------
Result<GoalId> Mission::submit(Goal p_goal, std::string p_speaker)
{
    if (!m_supervisor)
    {
        return failure("submit: the mission reaches no goal: it needs a PDDL "
                       "domain, and no behavior tree nor GRAFCET in charge");
    }
    // The first goal starts the mission: what is wrong there is an answer too.
    try
    {
        start();
    }
    catch (std::exception const& error)
    {
        return failure(std::string("submit: ") + error.what());
    }
    ROBOTIK_TRY_LET(
        goal, within("submit", m_runner->planner()->check(std::move(p_goal))));
    if (m_status != Status::RUNNING)
    {
        // Another job starts: how the last one ended does not count.
        m_supervisor->forgetFailures();
    }
    std::optional<GoalId> const id = m_supervisor->agenda().add(
        { .goal = std::move(goal), .speaker = std::move(p_speaker) });
    if (!id)
    {
        return failure("submit: too many goals wait");
    }
    m_status = Status::RUNNING;
    m_controller_stopped = false;
    return *id;
}

// -----------------------------------------------------------------------------
Result<GoalId> Mission::submit(std::string_view p_goal)
{
    ROBOTIK_TRY_LET(goal, parseGoal(p_goal));
    return submit(std::move(goal));
}

// -----------------------------------------------------------------------------
bool Mission::cancel(GoalId p_goal)
{
    return m_supervisor && m_supervisor->cancel(p_goal);
}

// -----------------------------------------------------------------------------
void Mission::cancel()
{
    if (m_supervisor)
    {
        m_supervisor->cancel();
    }
}

// -----------------------------------------------------------------------------
bool Mission::choose(std::string_view p_object)
{
    return m_supervisor && m_supervisor->choose(p_object);
}

// -----------------------------------------------------------------------------
std::optional<GoalState> Mission::goalState(GoalId p_goal) const
{
    return m_supervisor ? m_supervisor->agenda().state(p_goal) : std::nullopt;
}

// -----------------------------------------------------------------------------
Result<Truth> Mission::evaluate(std::string_view p_goal) const
{
    ROBOTIK_TRY_LET(goal, parseGoal(p_goal));
    return evaluate(std::move(goal));
}

// -----------------------------------------------------------------------------
Result<Truth> Mission::evaluate(Goal p_goal) const
{
    ROBOTIK_TRY_LET(goal, complete("evaluate", std::move(p_goal)));
    return m_knowledge->evaluate(goal, m_cell_context);
}

// -----------------------------------------------------------------------------
Result<std::vector<Match>> Mission::query(std::string_view p_goal) const
{
    ROBOTIK_TRY_LET(goal, parseGoal(p_goal));
    return query(std::move(goal));
}

// -----------------------------------------------------------------------------
Result<std::vector<Match>> Mission::query(Goal p_goal) const
{
    ROBOTIK_TRY_LET(goal, complete("query", std::move(p_goal)));
    return m_knowledge->query(goal, m_cell_context);
}

// -----------------------------------------------------------------------------
Result<Goal> Mission::complete(std::string_view p_where, Goal p_goal) const
{
    if (!m_knowledge)
    {
        return failure(std::string(p_where) +
                       ": the mission has no PDDL domain, or has not started");
    }
    return within(p_where, m_knowledge->complete(std::move(p_goal)));
}

// -----------------------------------------------------------------------------
void Mission::stop()
{
    // Before the rest: a skill that must go on does not end with the tree that
    // asked for it. After it: what a program asked for ends too.
    m_scheduler->stopAll();
    if (m_supervisor)
    {
        m_supervisor->stop();
    }
    else
    {
        m_runner->pause();
    }
}

// -----------------------------------------------------------------------------
void Mission::pause()
{
    m_runner->pause();
}

// -----------------------------------------------------------------------------
void Mission::resume()
{
    m_runner->resume();
}

// -----------------------------------------------------------------------------
void Mission::replan(std::string p_cause)
{
    if (PlanExecutor* const planner = m_runner->planner())
    {
        planner->replan(std::move(p_cause));
    }
}

// -----------------------------------------------------------------------------
GrafcetController* Mission::grafcet()
{
    return m_runner->grafcet();
}

// -----------------------------------------------------------------------------
void Mission::learn(ToldFact p_fact)
{
    // Before: the start forgets what the robot believed.
    start();
    bool const known = m_supervisor && m_supervisor->isKnown(p_fact);
    for (AskRule const& rule : m_planning.asked())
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
void Mission::setTime(Seconds p_time, Seconds p_dt)
{
    // The hour of the same instant as p_time (the clock may be ahead).
    Seconds const hour =
        Seconds(std::fmod(m_cell.timeOfDay().value() -
                              (m_cell.time() - p_time).value() + Clock::DAY_S,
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
        // The only robot: the cell refuses an implicit one among several.
        p_id = m_cell.robot().id();
    }
    for (RobotContext& context : m_contexts)
    {
        if (context.robot.id() == p_id)
        {
            return context;
        }
    }
    throw std::invalid_argument("The cell has no robot '" + std::string(p_id) +
                                "'");
}

// -----------------------------------------------------------------------------
bt::NodeFactory& Mission::factory()
{
    return *m_factory;
}

// -----------------------------------------------------------------------------
TreeClock Mission::treeClock() const
{
    // Timeout, Delay, Wait and Cooldown read the clock of the mission: in a
    // simulation they follow pause, speed and the step, and a run is
    // reproducible.
    return [this]
    {
        std::chrono::duration<double> const elapsed(m_cell.time().value());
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
    metrics.set("time", m_cell.time().value());
    metrics.set("time_of_day", m_cell.timeOfDay().value());
    metrics.set("controller.success", m_status == Status::SUCCESS ? 1.0 : 0.0);
    for (RobotRuntime const* runtime : std::as_const(m_cell).runtimes())
    {
        if (runtime->robot().joints().countJoints() == 0U)
        {
            continue;
        }
        MotionMonitor const& meter = runtime->motionMonitor();
        std::string const prefix = "motion." + runtime->robot().id() + ".";
        metrics.set(prefix + "max_acceleration", meter.maxAcceleration());
        metrics.set(prefix + "max_jerk", meter.maxJerk());
        metrics.set(prefix + "max_tracking_error", meter.maxTrackingError());
    }
    m_runner->measure(metrics);
    if (m_supervisor)
    {
        m_supervisor->measure(metrics);
    }
    if (m_beliefs.tracking())
    {
        Beliefs::Counts const& counts = m_beliefs.counts();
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
    RoboticCell const& cell = p_mission.cell();
    return cell.runtimes().size() == 1U &&
                   isInBaseFrame(p_mission.cellContext())
               ? cell.robot().base().pose
               : Pose{ Vector3::ZERO, Quaternion{} };
}

} // namespace robotik
