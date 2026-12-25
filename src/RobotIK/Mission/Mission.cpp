// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include "BlackThorn/Builder/Yaml.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#define SKILL_PRIORITY 100
#define STOP_PRIORITY 1000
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
    m_queries = missionQueries();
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
    connectPerception();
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
        m_role_planner = *m_spec.controller.planner;
        m_agenda = std::make_unique<Agenda>(*m_spec.role);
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
    addSkills();
    registerSkills(*m_factory, *m_scheduler);
    // With a dialog, a planner without goal waits for the first request.
    if (m_spec.controller.planner &&
        (!m_spec.controller.planner->goal.empty() ||
         !m_spec.controller.planner->goal_pddl.empty()))
    {
        achieve(*m_spec.controller.planner);
    }
    if (m_agenda)
    {
        checkRole();
    }
    if (m_spec.controller.grafcet)
    {
        auto loaded = GrafcetController::load(
            *m_spec.controller.grafcet, *m_scheduler, m_planning);
        if (!loaded)
        {
            throw std::runtime_error("GRAFCET: " + loaded.error());
        }
        m_grafcet = loaded.take();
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
void Mission::connectPerception()
{
    // The cameras of the robots and of the cell, with what carries them.
    std::vector<RobotRuntime*> carriers;
    for (std::unique_ptr<RobotRuntime> const& robot : m_team.runtimes())
    {
        carriers.push_back(robot.get());
    }
    carriers.push_back(&m_team.getDevices());
    for (RobotRuntime* carrier : carriers)
    {
        RobotRuntime& runtime = *carrier;
        SensorSet& sensors = runtime.getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            auto* camera = dynamic_cast<Camera*>(&sensors[i]);
            if (camera == nullptr)
            {
                continue;
            }
            m_taken.reserve(m_taken.size() + 1U);
            // In the step of the robots: only note the picture, the
            // detectors run after the move (perceive).
            camera->onFrame(
                [this, &runtime, camera](CameraFrame const& /*p_frame*/)
                {
                    bool const noted = std::ranges::any_of(
                        m_taken, [camera](TakenPicture const& p_taken)
                        { return p_taken.camera == camera; });
                    if (!noted)
                    {
                        m_taken.push_back({ camera, &runtime });
                    }
                });
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::perceive()
{
    for (TakenPicture const& taken : m_taken)
    {
        m_detection_camera = taken.camera;
        RobotRuntime& runtime = *taken.carrier;
        Detections const& detections = m_perception.process(taken.camera->getFrame());
        // The frame is in the base frame of its carrier; the beliefs in the
        // base frame of a robot alone, or in the world frame (several
        // robots, or perception.frame: world).
        if (isInBaseFrame(m_cell_context) && m_robots.size() == 1U &&
            &runtime.robot() == m_robots.front())
        {
            m_beliefs.update(detections);
            continue;
        }
        Detections lifted = detections;
        lifted.camera = beliefFrame(*this).inverse() * runtime.robot().getBase().pose * lifted.camera;
        m_beliefs.update(lifted);
    }
    m_taken.clear();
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
    m_stalled_steps = 0U;

    m_team.getResources().restoreAll();
    m_scheduler->reset();
    m_detection_camera = nullptr;
    m_taken.clear();
    resetRobots(p_seed);
    m_beliefs.clear();

    loadTree();
    if (m_dialog)
    {
        // Back to the planner of the mission: no request yet.
        m_dialog->reset();
        if (m_dialog->m_start)
        {
            PlannerSpec const& start = *m_dialog->m_start;
            if (start.goal.empty() && start.goal_pddl.empty())
            {
                m_executor.reset();
                m_spec.controller.planner = start;
            }
            else
            {
                achieve(start);
            }
        }
    }
    if (m_agenda)
    {
        m_executor.reset();
        m_investigating = false;
        m_agenda_replans = 0U;
        m_agenda->reset();
    }
    if (m_executor)
    {
        m_executor->reset(p_seed);
    }
    if (m_grafcet)
    {
        m_grafcet->reset();
    }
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
    // The decision side gets the time measured since its last tick: the
    // asked dt in a simulation, the true one on hardware. A clock that did
    // not move skips the tick. With a decision period, it ticks once its
    // period went by, and the robots move at each step in between: one
    // thread, one clock, so a run stays the same from one time to the next.
    Seconds const before = m_team.time();
    Seconds const elapsed = m_ticked ? before - m_last_tick : p_dt;
    bool const stalled = !(elapsed.value() > 0.0);
    // Half a step of margin: a period of five steps stays five steps when
    // the sum of the steps rounds below it.
    bool const due =
        !m_ticked || elapsed.value() >= m_spec.controller.decision_period.value() -
                                            0.5 * p_dt.value();
    if (stalled)
    {
        ++m_stalled_steps;
    }
    else if (due)
    {
        m_ticked = true;
        m_last_tick = before;
    }
    if (!m_suspended && !stalled && due)
    {
        beforeDecide(before, elapsed);
        setTime(before, elapsed);
        if (m_agenda && !m_controller_stopped)
        {
            if (m_agenda->hasNext())
            {
                nextGoal();
            }
            if (m_agenda->isRunning() && m_investigating)
            {
                investigate();
            }
            else if (m_agenda->isRunning())
            {
                endGoal(m_executor->tick(m_cell_context));
            }
            else if (m_dialog)
            {
                // A goal dropped (stop, another request): its skills end.
                m_executor.reset();
            }
            // Without anybody to serve, the run ends with the last goal.
            m_status = m_dialog || !m_agenda->isDone() ? Status::RUNNING
                       : m_agenda->countFailed() > 0U  ? Status::FAILURE
                                                       : Status::SUCCESS;
        }
        else if (m_executor && !m_controller_stopped)
        {
            m_status = m_executor->tick(m_cell_context);
            if (m_dialog &&
                (m_status == Status::SUCCESS || m_status == Status::FAILURE))
            {
                // A request ended; the robot waits for the next one.
                Status const ended = std::exchange(m_status, Status::RUNNING);
                m_executor.reset();
                m_dialog->ended(*this, ended);
            }
        }
        else if (m_tree && !m_controller_stopped)
        {
            m_status = toStatus(m_tree->tick());
        }
        else if (m_grafcet && !m_controller_stopped)
        {
            m_status = m_grafcet->tick(m_cell_context);
        }
        m_scheduler->update(m_cell_context, m_contexts);
    }

    RobotRuntime::StepStatus const moved = m_team.step(p_dt);
    perceive();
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
    return m_tree != nullptr || m_executor != nullptr || m_grafcet != nullptr ||
           m_dialog != nullptr || m_agenda != nullptr;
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
std::vector<ConditionQuery> Mission::missionQueries() const
{
    using Arguments = std::vector<std::string>;
    std::vector<ConditionQuery> queries;

    auto skill = [this](Arguments const& p_args,
                        int p_kind) -> std::optional<double>
    {
        SkillId const id = m_scheduler->find(p_args[0]);
        if (id == NO_SKILL)
        {
            throw std::invalid_argument("unknown skill '" + p_args[0] + "'");
        }
        for (SkillRun const& run : m_scheduler->trace())
        {
            if (run.skill != id)
            {
                continue;
            }
            bool const hit =
                p_kind == 0 ? run.state != SkillState::Waiting
                            : run.state == (p_kind == 1 ? SkillState::Succeeded
                                                        : SkillState::Failed);
            if (hit)
            {
                return 1.0;
            }
        }
        return 0.0;
    };
    queries.push_back({ "skill_started",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 0); } });
    queries.push_back({ "skill_succeeded",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 1); } });
    queries.push_back({ "skill_failed",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 2); } });

    // --- What the robot believes, to compare with the truth ---------------
    // (believed (in red_cube box)): the observer of the planner on the
    // beliefs; no answer when it cannot tell.
    queries.push_back(
        { "believed",
          1U,
          std::numeric_limits<std::size_t>::max(),
          [this](Arguments const& p_args) -> std::optional<double>
          {
              Observer const* observer = m_planning.observer(p_args[0]);
              if (observer == nullptr)
              {
                  throw std::invalid_argument(
                      "no observer for the predicate '" + p_args[0] +
                      "' (the scenario logic gives them to the planner)");
              }
              Args const args(p_args.begin() + 1, p_args.end());
              switch ((*observer)(m_cell_context, args))
              {
                  case Truth::True:
                      return 1.0;
                  case Truth::False:
                      return 0.0;
                  default:
                      return std::nullopt;
              }
          },
          true });
    queries.push_back(inputQuery(m_spec.inputs));
    // What the robot knows of the objects: an assertion may ask it as a
    // tree does.
    BeliefThresholds thresholds;
    thresholds.max_age = m_spec.perception.max_age;
    for (ConditionQuery& query :
         beliefVocabulary(m_cell_context, thresholds).queries)
    {
        if (query.name == "confirmed" || query.name == "visible" ||
            query.name == "located" || query.name == "memory")
        {
            queries.push_back(std::move(query));
        }
    }
    return queries;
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
    if (m_grafcet)
    {
        throw std::runtime_error("achieve: the controller is a GRAFCET; "
                                 "give a GRAFCET or a goal, not both");
    }
    if (!m_engine || m_engine_domain != p_spec.domain)
    {
        m_engine = makeKairosPlanner();
        m_engine_domain = p_spec.domain;
    }
    auto executor = std::make_unique<PlanExecutor>(p_spec,
                                                   m_entities,
                                                   m_planning,
                                                   m_spec.id,
                                                   *m_factory,
                                                   *m_scheduler,
                                                   m_engine);
    executor->clock(treeClock());
    executor->maxAge(m_spec.perception.max_age);
    executor->reset(m_seed);
    m_executor = std::move(executor);
    m_spec.controller.planner = std::move(p_spec);
    m_status = Status::IDLE;
    m_controller_stopped = false;
}

// -----------------------------------------------------------------------------
void Mission::checkRole() const
{
    RoleSpec const& role = *m_spec.role;
    // The executor checks the domain, the facts and the goals, as for a goal
    // of the scenario.
    PlannerSpec all = m_role_planner;
    all.method = PlannerMethod::Search;
    all.goal = role.goals;
    all.goal.insert(all.goal.end(), role.rest.begin(), role.rest.end());
    PlanExecutor const checked(
        all, m_entities, m_planning, m_spec.id, *m_factory, *m_scheduler);
    DomainSchema const& domain = checked.schema();
    for (Literal const& served : role.serve)
    {
        std::string const where = "mission.serve: " + toString(served) + ": ";
        auto const predicate = domain.predicates.find(served.atom.predicate);
        if (!served.positive || predicate == domain.predicates.end())
        {
            throw std::runtime_error(
                where + (served.positive ? "unknown predicate"
                                         : "a goal to serve is not negative"));
        }
        std::size_t const count = predicate->second.types.size();
        if (count != served.atom.args.size())
        {
            throw std::runtime_error(where + "expects " +
                                     std::to_string(count) + " argument(s)");
        }
        if (std::ranges::count_if(role.serve,
                                  [&served](Literal const& p_other) noexcept
                                  {
                                      return p_other.atom.predicate ==
                                             served.atom.predicate;
                                  }) > 1)
        {
            throw std::runtime_error(where + "a predicate is served once");
        }
        if (std::ranges::find(m_planning.getOffered(), served.atom.predicate) ==
            m_planning.getOffered().end())
        {
            throw std::runtime_error(where +
                                     "the logic does not offer this goal "
                                     "(PlanningDomain::offer)");
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::nextGoal()
{
    AgendaGoal const& next = m_agenda->start();
    m_investigating = false;
    PlannerSpec spec = m_role_planner;
    spec.goal = next.goal;
    spec.goal_pddl = next.goal_pddl;
    try
    {
        achieve(std::move(spec));
    }
    catch (std::runtime_error const& error)
    {
        // The goals of the role are checked at the start: this one comes
        // from a person, and must not stop the robot.
        if (next.origin != AgendaGoal::Origin::Request)
        {
            throw;
        }
        AgendaGoal const refused = next;
        m_agenda->end(false);
        if (m_dialog)
        {
            m_dialog->concluded(refused, PlanFailure::BadSetup);
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::endGoal(Status p_status)
{
    if (p_status != Status::SUCCESS && p_status != Status::FAILURE)
    {
        return;
    }
    PlanFailure const cause = m_executor->getFailureCause();
    if (cause == PlanFailure::NoPlan && m_dialog &&
        m_agenda->getCurrent()->origin != AgendaGoal::Origin::Rest)
    {
        // Not for another cause: an answer does not repair a gripper, nor
        // give time to a planner.
        m_dialog->prepareQuestions(*this, *m_agenda->getCurrent());
        m_investigating = true;
        investigate();
        return;
    }
    concludeGoal(cause);
}

// -----------------------------------------------------------------------------
void Mission::investigate()
{
    std::optional<std::string> question =
        m_dialog->nextQuestion(*this, *m_agenda->getCurrent());
    if (!question)
    {
        return; // The planner searches.
    }
    m_investigating = false;
    if (question->empty())
    {
        concludeGoal(PlanFailure::NoPlan);
        return;
    }
    m_agenda_replans += m_executor->replans();
    m_agenda->park(std::move(*question));
    m_executor.reset();
}

// -----------------------------------------------------------------------------
void Mission::concludeGoal(PlanFailure p_failure)
{
    AgendaGoal const goal = *m_agenda->getCurrent();
    m_agenda_replans += m_executor->replans();
    m_agenda->end(p_failure == PlanFailure::None);
    if (m_dialog)
    {
        m_dialog->concluded(goal, p_failure);
        m_executor.reset();
    }
}

// -----------------------------------------------------------------------------
void Mission::learn(ToldFact p_fact)
{
    for (AskRule const& rule : m_planning.getAsked())
    {
        if (rule.predicate == p_fact.predicate && rule.revise)
        {
            rule.revise(m_beliefs, p_fact.args);
        }
    }
    m_beliefs.learn(std::move(p_fact));
    if (m_agenda)
    {
        m_agenda->resume();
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
void Mission::addSkills()
{
    auto describe =
        [](std::string p_name, std::vector<ResourceRequirement> p_resources)
    {
        SkillSpec description;
        description.name = std::move(p_name);
        description.resources = std::move(p_resources);
        description.priority = SKILL_PRIORITY;
        return description;
    };

    // Home and Stop of each robot; "left.Home" when the team has several.
    SkillScheduler& skills = *m_scheduler;
    auto const& robots = m_team.runtimes();
    for (std::unique_ptr<RobotRuntime> const& robot : robots)
    {
        ActuatorSet const& actuators = robot->robot().getActuators();
        std::string const scope =
            robots.size() > 1U ? robot->robot().getId() + "." : std::string();

        std::vector<ResourceRequirement> arm;
        if (auto const* group = actuators.findFirst<JointGroup>())
        {
            arm.push_back({ actuators.getResource(*group) });
        }
        std::vector<ResourceRequirement> everything;
        for (std::size_t i = 0; i < actuators.countDevices(); ++i)
        {
            everything.push_back(
                { actuators.getResource(i), Access::Exclusive });
        }
        if (!arm.empty())
        {
            SkillSpec home = describe(scope + "Home", arm);
            home.robot = robot->robot().getId();
            home.description = "Go back to the rest pose.";
            skills.add<HomeSkill>(std::move(home));
        }
        if (!everything.empty())
        {
            SkillSpec stop = describe(scope + "Stop", everything);
            stop.priority = STOP_PRIORITY;
            stop.urgent = true;
            stop.robot = robot->robot().getId();
            // A person who says "stop" never waits for the language model.
            stop.description = "Stop at once.";
            stop.keywords = { "stop", "halt", "arrête", "stoppe" };
            skills.add<StopSkill>(std::move(stop));
        }
    }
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
//! Adds to @p p_texts the name of each @c Condition of a tree written as a
//! condition text: it starts with a parenthesis.
static void collectConditionTexts(bt::YamlNode const& p_node,
                                  std::vector<std::string>& p_texts)
{
    if (p_node.isMap())
    {
        p_node.forEachMap(
            [&p_texts](std::string_view p_key, bt::YamlNode p_child)
            {
                if (p_key == "Condition" && p_child.isMap())
                {
                    bt::YamlNode const name = p_child.child("name");
                    if (name.valid() && name.isScalar())
                    {
                        std::string const text = name.scalar();
                        if (text.starts_with('(') &&
                            std::ranges::find(p_texts, text) == p_texts.end())
                        {
                            p_texts.push_back(text);
                        }
                    }
                }
                collectConditionTexts(p_child, p_texts);
            });
    }
    else if (p_node.isSeq())
    {
        p_node.forEachSeq([&p_texts](bt::YamlNode p_item)
                          { collectConditionTexts(p_item, p_texts); });
    }
}

// -----------------------------------------------------------------------------
void Mission::loadTree()
{
    m_tree.reset();
    m_status = Status::IDLE;
    std::filesystem::path const& file = m_spec.controller.behavior_tree;
    if (file.empty())
    {
        return;
    }
    m_blackboard = std::make_shared<bt::Blackboard>();
    // The conditions written as text read the beliefs of the team.
    auto yaml = bt::YamlDocument::parseFile(file.string());
    if (!yaml)
    {
        throw std::runtime_error("Behavior tree '" + file.string() +
                                 "': " + yaml.getError());
    }
    std::vector<std::string> texts;
    collectConditionTexts(yaml.getValue().root(), texts);
    if (!texts.empty())
    {
        CellContext const& context = m_cell_context;
        BeliefThresholds thresholds;
        thresholds.max_age = m_spec.perception.max_age;
        Result<void> const registered =
            registerConditions(*m_factory,
                               texts,
                               beliefVocabulary(context, thresholds),
                               [&context] { return beliefMetrics(context); });
        if (!registered)
        {
            throw std::runtime_error("Behavior tree '" + file.string() +
                                     "': " + registered.error());
        }
    }
    auto built = bt::Builder::fromFile(*m_factory, file.string(), m_blackboard);
    if (!built)
    {
        throw std::runtime_error("Behavior tree '" + file.string() +
                                 "': " + built.getError());
    }
    m_tree = std::move(built.getValue());
    m_tree->clock(treeClock());
}

// -----------------------------------------------------------------------------
bt::NodeFactory& Mission::factory()
{
    return *m_factory;
}

// -----------------------------------------------------------------------------
bt::Tree const* Mission::tree() const
{
    return m_executor ? m_executor->tree() : m_tree.get();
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
    if (m_executor)
    {
        metrics.set("planner.plans",
                    static_cast<double>(m_executor->history().size()));
        metrics.set("planner.replans",
                    static_cast<double>(m_executor->replans()));
        metrics.set("planner.steps",
                    static_cast<double>(m_executor->plan().size()));
        metrics.set("planner.done", static_cast<double>(m_executor->done()));
    }
    if (m_agenda)
    {
        metrics.set("mission.done", m_agenda->countDone());
        metrics.set("mission.failed", m_agenda->countFailed());
        metrics.set("mission.waiting",
                    static_cast<double>(m_agenda->countWaiting()));
        metrics.set("mission.questions", m_agenda->countQuestions());
        metrics.set("mission.replans", m_agenda_replans);
    }
    if (m_grafcet)
    {
        metrics.set("grafcet.firings",
                    static_cast<double>(m_grafcet->countFirings()));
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
