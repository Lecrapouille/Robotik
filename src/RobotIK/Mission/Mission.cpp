// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"

#include "RobotIK/Autonomy/Perception/BeliefQueries.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Common/SExpression.hpp"
#include "RobotIK/Mission/Story/Story.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#define SKILL_PRIORITY 100
#define STOP_PRIORITY 1000
#define WORLD_MODEL_GATE_M 0.10
/// Height of the words of a robot above its base (m).
#define ROBOT_SPEECH_HEIGHT_M 1.0
/// A voice is the person of the beliefs within this distance (m).
#define SPEAKER_MATCH_M 1.0

namespace robotik
{

/// The world, once the mission is checked against it: a story that names
/// what the world does not have stops the build before any robot.
static CellDesc checked(CellDesc p_desc, MissionSpec const& p_spec)
{
    robotik::require(validate(p_desc, p_spec));
    return p_desc;
}

Mission::Mission(compages::world::World& p_world,
                 CellDesc p_desc,
                 MissionSpec p_spec,
                 SceneView* p_view,
                 ScenarioLogic* p_logic)
    : m_cell(p_world, checked(std::move(p_desc), p_spec), p_view),
      m_spec(std::move(p_spec)),
      m_logic(p_logic),
      m_view(p_view),
      m_scheduler(std::make_unique<SkillScheduler>(m_cell.getResources())),
      m_faults(m_spec.faults, m_spec.random_faults),
      m_factory(std::make_unique<bt::NodeFactory>())
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        robot->setLocalization(m_spec.localization);
    }
    m_queries = missionQueries();
    if (m_cell.runtimes().size() > 1U)
    {
        m_team = m_cell.robots();
    }
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        m_contexts.push_back(
            RobotContext{ robot->robot(), m_world_model, {}, {}, m_team });
    }
    connectPerception();

    // --- Where the beliefs about each prop come from. -----------------------
    bool const blind = m_cell.isBlind();
    // Beliefs a scenario logic adds itself follow the default level.
    m_any_sensed = fidelityOf(m_spec.perception, "", blind) ==
                   PerceptionFidelity::Sensed;
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type != EntityDesc::Type::Prop &&
            entity.type != EntityDesc::Type::Actor)
        {
            continue;
        }
        PerceptionFidelity const level =
            fidelityOf(m_spec.perception, entity.id, blind);
        m_perception_levels[entity.id] = level;
        m_oracle = m_oracle || level != PerceptionFidelity::Sensed;
        m_any_sensed = m_any_sensed || level == PerceptionFidelity::Sensed;
    }

    // The scenario logic adds its skills, detectors and dressing; it may also
    // tune the physics or plug its own backend, built just after.
    if (m_logic != nullptr)
    {
        m_logic->setup(*this, p_view);
    }
    m_cell.connect();
    if (m_any_sensed)
    {
        m_world_model.gate(WORLD_MODEL_GATE_M);
    }

    addSkills();
    registerSkills(*m_factory, *m_scheduler);
    if (m_spec.controller.planner)
    {
        achieve(*m_spec.controller.planner);
    }
    // After the scenario logic: the story may name its metrics and queries.
    bool const actors = std::ranges::any_of(
        m_cell.getDesc().entities,
        [](EntityDesc const& p_entity)
        { return p_entity.type == EntityDesc::Type::Actor; });
    if (actors || !m_spec.story.events.empty())
    {
        m_story = std::make_unique<Story>(m_spec.story,
                                          m_cell.getDesc(),
                                          [this](std::string_view p_text)
                                          { return compile(p_text); },
                                          m_story_actions);
    }
    reset();
}

Mission::~Mission() = default;

void Mission::addStoryAction(CustomStoryAction p_action)
{
    if (m_story)
    {
        throw std::logic_error("addStoryAction('" + p_action.keyword +
                               "'): the story is built; add it in ScenarioLogic::setup");
    }
    if (std::ranges::find(STORY_KEYWORDS, p_action.keyword) != STORY_KEYWORDS.end() ||
        std::ranges::find(m_story_actions, p_action.keyword, &CustomStoryAction::keyword) !=
            m_story_actions.end())
    {
        throw std::invalid_argument("the story already has an action '" + p_action.keyword + "'");
    }
    if (p_action.keyword.empty() || !p_action.play)
    {
        throw std::invalid_argument("a story action needs a keyword and a play function");
    }
    m_story_actions.push_back(std::move(p_action));
}

void Mission::connectPerception()
{
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        RobotRuntime& runtime = *robot;
        SensorSet& sensors = runtime.getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            auto* camera = dynamic_cast<Camera*>(&sensors[i]);
            if (camera == nullptr)
            {
                continue;
            }
            camera->onFrame(
                [this, &runtime](CameraFrame const& p_frame)
                {
                    Detections const& detections = m_perception.process(p_frame);
                    if (m_cell.runtimes().size() == 1U)
                    {
                        m_world_model.update(detections);
                        return;
                    }
                    // Shared beliefs live in the world frame.
                    Detections lifted = detections;
                    lifted.camera = runtime.robot().getBase().pose * lifted.camera;
                    m_world_model.update(lifted);
                });
        }
    }
}

void Mission::reset(Seed p_seed)
{
    m_seed = p_seed;
    m_controller_stopped = false;
    m_ticked = false;
    m_last_tick = Seconds{};
    m_stalled_steps = 0U;

    m_cell.getResources().restoreAll();
    m_scheduler->reset();
    m_faults.reset(p_seed.derive("faults"));
    m_perception_random = Random(p_seed.derive("perception"));

    m_cell.reset(p_seed);

    // The robot only knows the nominal layout (in its base frame); the true
    // positions are randomized by the cell.
    Pose const to_base = trueBeliefFrame().inverse();
    m_world_model.clear();
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            m_world_model.add(
                entity.id,
                to_base * m_cell.requireDescribedPose(entity.id).position,
                entity.shape->size);
        }
    }
    if (m_story)
    {
        m_story->reset(*this, m_view, p_seed);
    }
    m_heard = 0U;

    loadTree();
    if (m_executor)
    {
        m_executor->reset(p_seed);
    }
    if (m_logic != nullptr)
    {
        m_logic->reset(*this, p_seed);
    }
}

void Mission::step(Seconds p_dt)
{
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument("Mission::step: dt must be positive "
                                    "and finite");
    }
    // The decision side gets the time measured since its last tick: the
    // asked dt in a simulation, the true one on hardware. A clock that did
    // not move skips the tick.
    Seconds const before = time();
    Seconds const elapsed = m_ticked ? before - m_last_tick : p_dt;
    bool const stalled = !(elapsed.value() > 0.0);
    if (stalled)
    {
        ++m_stalled_steps;
    }
    else
    {
        m_ticked = true;
        m_last_tick = before;
    }
    if (!m_suspended && !stalled)
    {
        m_faults.update(m_cell.getResources(), before, elapsed);
        // One context per robot, in the same order (see the constructor).
        for (RobotContext& context : m_contexts)
        {
            context.time = before;
            context.dt = elapsed;
        }
        if (m_executor && !m_controller_stopped)
        {
            m_status = m_executor->tick(m_contexts.front());
        }
        else if (m_tree && !m_controller_stopped)
        {
            m_status = toStatus(m_tree->tick());
        }
        m_scheduler->update(m_contexts);
    }

    m_cell.step(p_dt);
    if (m_oracle)
    {
        perceiveTruth();
    }

    if (m_suspended)
    {
        return;
    }
    // What the robots said joins what the actors say; then the actors play,
    // and the microphones hear the sentences of this step.
    speak();
    if (m_story)
    {
        m_story->step(*this, m_view, p_dt);
    }
    hear();
    if (m_logic != nullptr)
    {
        // The robot side sees the time after the physics step, like status,
        // and the duration of that step as the clock measured it.
        for (RobotContext& context : m_contexts)
        {
            context.time = time();
            context.dt = time() - before;
        }
        m_logic->act(m_contexts.front(), p_dt);
        m_logic->simulate(m_cell, p_dt);
        m_logic->observe(std::as_const(*this), p_dt);
        if (m_tree == nullptr && m_executor == nullptr)
        {
            switch (m_logic->status(m_contexts.front()))
            {
                case Status::SUCCESS:
                    m_status = Status::SUCCESS;
                    break;
                case Status::FAILURE:
                    m_status = Status::FAILURE;
                    break;
                default:
                    break;
            }
        }
    }
}

/// True when something can still see: no sensor at all, or one of some
/// robot works.
static bool canSee(RoboticCell& p_cell, bool p_without_sensor)
{
    bool any = false;
    bool sees = false;
    for (std::unique_ptr<RobotRuntime> const& robot : p_cell.runtimes())
    {
        SensorSet const& sensors = robot->getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            any = true;
            sees = sees || sensors.isAvailable(i);
        }
    }
    return sees || (!any && p_without_sensor);
}

void Mission::observe()
{
    if (!canSee(m_cell, true))
    {
        return;
    }
    Pose const to_base = trueBeliefFrame().inverse();
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            m_world_model.place(entity.id,
                                to_base * m_cell.requirePose(entity.id).position,
                                time());
        }
    }
}

void Mission::speak()
{
    for (std::unique_ptr<RobotRuntime> const& runtime : m_cell.runtimes())
    {
        ActuatorSet& actuators = runtime->robot().getActuators();
        for (std::size_t i = 0; i < actuators.countDevices(); ++i)
        {
            auto* voice = dynamic_cast<Speaker*>(&actuators[i]);
            if (voice == nullptr)
            {
                continue;
            }
            for (Speaker::Sentence& sentence : voice->takeSaid())
            {
                if (m_view != nullptr)
                {
                    m_view->say(m_cell.entity(runtime->robot().getId()),
                                sentence.text,
                                Length(ROBOT_SPEECH_HEIGHT_M));
                }
                if (m_story)
                {
                    m_story->addUtterance(
                        *this, Utterance{ sentence.time,
                                          runtime->robot().getId(),
                                          std::move(sentence.id),
                                          std::move(sentence.text),
                                          std::move(sentence.to) });
                }
            }
        }
    }
}

void Mission::hear()
{
    if (!m_story)
    {
        return;
    }
    // A perfect transcript of the sentences said within range (a mock of
    // speech recognition, see Microphone.hpp). A recognizer gives the words
    // of a person when the sentence ends: the sentences wait, in order,
    // while their actor still speaks.
    std::vector<Utterance> const& said = m_story->utterances();
    for (; m_heard < said.size(); ++m_heard)
    {
        Utterance const& sentence = said[m_heard];
        if (m_story->isActor(sentence.speaker) &&
            m_story->requireSpeaking(sentence.speaker))
        {
            break;
        }
        Vector3 const from = m_cell.requirePose(sentence.speaker).position;
        // Who speaks, for the robot: the person of its beliefs nearest to
        // the voice (a mock of the direction of the sound), else unknown.
        Vector3 const voice = trueBeliefFrame().inverse() * from;
        std::string speaker = "unknown";
        double nearest = SPEAKER_MATCH_M;
        for (WorldPerson const& person : m_world_model.persons())
        {
            double const d = std::hypot(person.position.x - voice.x,
                                        person.position.y - voice.y);
            if (d <= nearest)
            {
                nearest = d;
                speaker = person.name;
            }
        }
        for (std::unique_ptr<RobotRuntime> const& runtime : m_cell.runtimes())
        {
            if (runtime->robot().getId() == sentence.speaker)
            {
                continue;
            }
            Vector3 const at = runtime->getTrueBase().pose.position;
            double const distance = std::hypot(from.x - at.x, from.y - at.y);
            SensorSet& sensors = runtime->getSensors();
            for (std::size_t i = 0; i < sensors.countDevices(); ++i)
            {
                auto* ear = dynamic_cast<Microphone*>(&sensors[i]);
                if (ear != nullptr && sensors.isAvailable(i) &&
                    distance <= ear->getConfig().range.value())
                {
                    ear->hear({ sentence.time, speaker, sentence.id,
                                sentence.text, sentence.to });
                }
            }
        }
    }
}

void Mission::perceiveTruth()
{
    // Same rule as the cameras: something must still be able to see.
    if (!canSee(m_cell, true))
    {
        return;
    }
    Pose const to_base = trueBeliefFrame().inverse();
    TruthNoise const& noise = m_spec.perception.noise;
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        PerceptionFidelity const level = perceptionOf(entity.id);
        bool const actor = entity.type == EntityDesc::Type::Actor;
        if (level == PerceptionFidelity::Sensed ||
            (entity.type != EntityDesc::Type::Prop && !actor))
        {
            continue;
        }
        // A hidden actor has left the scene: nobody can see it.
        if (actor && (!m_story || !m_story->requireShown(entity.id)))
        {
            continue;
        }
        Vector3 truth = m_cell.requirePose(entity.id).position;
        if (level == PerceptionFidelity::Truth)
        {
            if (actor)
            {
                m_world_model.observePerson(entity.id, to_base * truth, 1.0F,
                                            time(), BeliefSource::Truth);
            }
            else
            {
                m_world_model.place(
                    entity.id, to_base * truth, time(), BeliefSource::Truth);
            }
            continue;
        }
        // Noisy truth: in range of a robot, not missed, with noise.
        bool near = false;
        for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
        {
            near = near || norm(truth - robot->getTrueBase().pose.position) <=
                               noise.range;
        }
        if (!near || m_perception_random.chance(noise.dropout))
        {
            continue;
        }
        truth.x = m_perception_random.normal(truth.x, noise.sigma);
        truth.y = m_perception_random.normal(truth.y, noise.sigma);
        truth.z = m_perception_random.normal(truth.z, noise.sigma);
        if (actor)
        {
            m_world_model.observePerson(entity.id, to_base * truth, 1.0F,
                                        time(), BeliefSource::NoisyTruth);
        }
        else
        {
            m_world_model.place(
                entity.id, to_base * truth, time(), BeliefSource::NoisyTruth);
        }
    }
}

PerceptionFidelity Mission::perceptionOf(std::string_view p_id) const
{
    auto const found = m_perception_levels.find(p_id);
    return found != m_perception_levels.end() ? found->second
                                              : PerceptionFidelity::Sensed;
}

std::string Mission::perceptionSummary() const
{
    // The level of most props, then the exceptions: "truth, red_cube: sensed".
    std::map<PerceptionFidelity, int> count;
    for (auto const& [id, level] : m_perception_levels)
    {
        ++count[level];
    }
    if (count.empty())
    {
        return toString(m_spec.perception.fidelity);
    }
    // Ties go to the default level of the description.
    PerceptionFidelity main = m_spec.perception.fidelity;
    for (auto const& [level, n] : count)
    {
        main = n > count[main] ? level : main;
    }
    std::string text = toString(main);
    // In the order of the world file, as before.
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if ((entity.type == EntityDesc::Type::Prop ||
             entity.type == EntityDesc::Type::Actor) &&
            perceptionOf(entity.id) != main)
        {
            text += ", " + entity.id + ": " + toString(perceptionOf(entity.id));
        }
    }
    // A microphone hears the words of the story: a mock of the recognizer.
    for (RobotRuntime const* runtime : m_cell.runtimes())
    {
        if (runtime->getSensors().findFirst<Microphone>() != nullptr)
        {
            text += ", microphones: perfect transcript";
            break;
        }
    }
    return text;
}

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
    return m_cell.requireQuery(p_name, p_args);
}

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
            bool const hit = p_kind == 0
                                 ? run.state != SkillState::Waiting
                                 : run.state == (p_kind == 1
                                                     ? SkillState::Succeeded
                                                     : SkillState::Failed);
            if (hit)
            {
                return 1.0;
            }
        }
        return 0.0;
    };
    queries.push_back({ "skill_started", 1U, 1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 0); } });
    queries.push_back({ "skill_succeeded", 1U, 1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 1); } });
    queries.push_back({ "skill_failed", 1U, 1U,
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
              switch ((*observer)(m_contexts.front(), args))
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
    // Distance between where the robot believes an object is and where it
    // is. No answer when the object was never seen, its belief is older
    // than perception.max_age, or a gripper carries it (nobody tracks it).
    queries.push_back(
        { "belief_error",
          1U,
          1U,
          [this](Arguments const& p_args) -> std::optional<double>
          {
              // Throws for an unknown entity, as every query.
              Pose const truth = m_cell.requirePose(p_args[0]);
              compages::world::Entity const entity =
                  const_cast<RoboticCell&>(m_cell).entity(p_args[0]);
              if (WorldPerson const* person =
                      m_world_model.findPerson(p_args[0]))
              {
                  if (time() - person->seen > m_spec.perception.max_age)
                  {
                      return std::nullopt;
                  }
                  return norm(beliefFrame() * person->position -
                              truth.position);
              }
              WorldObject const* belief = m_world_model.find(p_args[0]);
              if (belief == nullptr || !observed(*belief) ||
                  time() - belief->seen >
                      m_spec.perception.max_age)
              {
                  return std::nullopt;
              }
              for (RobotRuntime const* robot : m_cell.runtimes())
              {
                  ActuatorSet const& actuators = robot->robot().getActuators();
                  for (std::size_t i = 0; i < actuators.countDevices(); ++i)
                  {
                      auto const* cup =
                          dynamic_cast<VacuumGripper const*>(&actuators[i]);
                      if (cup != nullptr && entity &&
                          m_cell.held(*cup) == entity.id())
                      {
                          return std::nullopt;
                      }
                  }
              }
              return norm(beliefFrame() * belief->position - truth.position);
          } });
    storyQueries(queries);
    return queries;
}

void Mission::achieve(PlannerSpec p_spec)
{
    if (!m_spec.controller.behavior_tree.empty())
    {
        throw std::runtime_error("achieve: the controller is a behavior tree; "
                                 "give a tree or a goal, "
                                 "not both");
    }
    std::vector<PlanningEntity> entities;
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        entities.push_back({ entity.id, entity.kind });
    }
    auto executor = std::make_unique<PlanExecutor>(p_spec,
                                                   entities,
                                                   m_planning,
                                                   m_spec.id,
                                                   *m_factory,
                                                   *m_scheduler);
    executor->clock(treeClock());
    executor->maxAge(m_spec.perception.max_age);
    executor->reset(m_seed);
    m_executor = std::move(executor);
    m_spec.controller.planner = std::move(p_spec);
    m_status = Status::IDLE;
    m_controller_stopped = false;
}
/// A run has a limit >= 0 and steps of dt > 0, both finite: otherwise the
/// clock never reaches the end and the loop never stops.
static void checkRun(Seconds p_limit, Seconds p_dt)
{
    if (!(p_limit.value() >= 0.0) || !std::isfinite(p_limit.value()) ||
        !(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument(
            "Mission::run: the limit must be >= 0 and dt > 0, both finite");
    }
}
SkillState Mission::run(SkillId p_skill, Seconds p_limit, Seconds p_dt)
{
    checkRun(p_limit, p_dt);
    m_scheduler->request(p_skill);
    Seconds const end = time() + p_limit;
    for (;;)
    {
        SkillState const state = m_scheduler->state(p_skill);
        bool const over = state == SkillState::Succeeded ||
                          state == SkillState::Failed ||
                          state == SkillState::Cancelled;
        if (over || time() >= end)
        {
            return state;
        }
        step(p_dt);
    }
}
Status Mission::run(Seconds p_limit, Seconds p_dt)
{
    checkRun(p_limit, p_dt);
    Seconds const end = time() + p_limit;
    while (m_status != Status::SUCCESS && m_status != Status::FAILURE &&
           time() < end)
    {
        step(p_dt);
    }
    return m_status;
}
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

    // Home and Stop of each robot; "left.Home" when the world has several.
    SkillScheduler& skills = *m_scheduler;
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        ResourceManager const& resources = robot->getResources();
        ActuatorSet const& actuators = robot->robot().getActuators();
        std::string const scope =
            m_cell.runtimes().size() > 1U ? robot->robot().getId() + "." : std::string();

        std::vector<ResourceRequirement> arm;
        if (auto const* group = actuators.findFirst<JointGroup>())
        {
            arm.push_back(resources.require(group->getName()));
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
            skills.add<HomeSkill>(std::move(home));
        }
        if (!everything.empty())
        {
            SkillSpec stop = describe(scope + "Stop", everything);
            stop.priority = STOP_PRIORITY;
            stop.urgent = true;
            stop.robot = robot->robot().getId();
            skills.add<StopSkill>(std::move(stop));
        }
    }
}
Pose Mission::beliefFrame() const
{
    return m_cell.runtimes().size() == 1U ? m_cell.runtime().robot().getBase().pose
                                 : Pose{ Vector3::ZERO, Quaternion{} };
}
Pose Mission::trueBeliefFrame() const
{
    return m_cell.runtimes().size() == 1U ? m_cell.runtime().getTrueBase().pose
                                 : Pose{ Vector3::ZERO, Quaternion{} };
}
RobotContext& Mission::requireContext(std::string_view p_id)
{
    for (RobotContext& context : m_contexts)
    {
        if (context.robot.getId() == p_id)
        {
            return context;
        }
    }
    throw std::invalid_argument("The world has no robot '" + std::string(p_id) +
                                "'");
}
/// Adds to @p p_texts the name of each @c Condition of a tree written as a
/// condition text: it starts with a parenthesis.
static void collectConditionTexts(ConfigNode const& p_node,
                                  std::vector<std::string>& p_texts)
{
    if (p_node.isMap())
    {
        for (auto const& [key, child] : p_node.entries())
        {
            if (key == "Condition" && child.isMap() && child.has("name") &&
                child.at("name").isScalar() &&
                child.at("name").scalar().starts_with('(') &&
                std::ranges::find(p_texts, child.at("name").scalar()) ==
                    p_texts.end())
            {
                p_texts.push_back(child.at("name").scalar());
            }
            collectConditionTexts(child, p_texts);
        }
    }
    else if (p_node.isSequence())
    {
        for (ConfigNode const& item : p_node.items())
        {
            collectConditionTexts(item, p_texts);
        }
    }
}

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
    // The conditions written as text read the beliefs of the first robot.
    Result<ConfigNode> const yaml = ConfigNode::load(file);
    if (!yaml)
    {
        throw std::runtime_error("Behavior tree '" + file.string() +
                                 "': " + yaml.error());
    }
    std::vector<std::string> texts;
    collectConditionTexts(yaml.value(), texts);
    if (!texts.empty())
    {
        if (m_contexts.empty())
        {
            throw std::runtime_error("Behavior tree '" + file.string() +
                                     "': a condition reads the beliefs of "
                                     "a robot, and the world has none");
        }
        RobotContext const& context = m_contexts.front();
        BeliefThresholds thresholds;
        thresholds.max_age = m_spec.perception.max_age;
        Result<void> const registered = registerConditions(
            *m_factory, texts, beliefVocabulary(context, thresholds),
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
bt::NodeFactory& Mission::factory()
{
    return *m_factory;
}
bt::Tree const* Mission::tree() const
{
    return m_executor ? m_executor->tree() : m_tree.get();
}
TreeClock Mission::treeClock() const
{
    // Timeout, Delay, Wait and Cooldown read the clock of the mission: in a
    // simulation they follow pause, speed and the step, and a run is
    // reproducible.
    return [this]
    {
        std::chrono::duration<double> const elapsed(time().value());
        return std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                elapsed));
    };
}
Trajectory Mission::requireTrajectory(std::string_view p_name,
                                     std::string_view p_robot) const
{
    auto const found = m_spec.trajectories.find(p_name);
    if (found == m_spec.trajectories.end())
    {
        throw std::invalid_argument("the scenario has no trajectory '" +
                                    std::string(p_name) + "'");
    }
    auto const* path = std::get_if<CartesianTrajectory>(&found->second);
    if (path == nullptr)
    {
        return found->second;
    }
    RobotRuntime const* runtime =
        p_robot.empty() ? &m_cell.runtime() : m_cell.runtime(p_robot);
    if (runtime == nullptr)
    {
        throw std::invalid_argument("the cell has no robot '" +
                                    std::string(p_robot) + "'");
    }
    Robot const& robot = runtime->robot();
    CartesianTrajectory result = *path;
    if (path->frame == robot.getId())
    {
        return result;
    }
    Pose const frame = path->frame.empty()
                           ? Pose{ Vector3::ZERO, Quaternion{} }
                           : m_cell.requireDescribedPose(path->frame);
    Pose const to_base = robot.getBase().pose.inverse() * frame;
    for (CartesianWaypoint& waypoint : result.waypoints)
    {
        waypoint.pose = to_base * waypoint.pose;
    }
    result.frame = robot.getId();
    return result;
}

Metrics Mission::metrics() const
{
    Metrics metrics;
    metrics.set("time", time().value());
    metrics.set("controller.success",
                m_status == Status::SUCCESS ? 1.0 : 0.0);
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
    if (m_logic != nullptr)
    {
        m_logic->measure(*this, metrics);
    }
    return metrics;
}
ConditionVocabulary Mission::vocabulary() const
{
    ConditionVocabulary vocabulary;
    Metrics const table = metrics();
    vocabulary.metrics.assign(table.names().begin(), table.names().end());
    vocabulary.queries = m_cell.getQueries();
    vocabulary.queries.insert(
        vocabulary.queries.end(), m_queries.begin(), m_queries.end());
    return vocabulary;
}
Result<Condition> Mission::compile(std::string_view p_text) const
{
    return compileCondition(p_text, vocabulary());
}
Evaluation Mission::evaluate(std::string_view p_condition) const
{
    Result<Condition> condition = compile(p_condition);
    if (!condition)
    {
        Evaluation failed;
        failed.detail = condition.error();
        return failed;
    }
    return robotik::evaluate(condition.value(), metrics());
}
std::optional<double> Mission::requireQuery(std::string_view p_term) const
{
    Result<Condition> condition = compile(p_term);
    if (!condition)
    {
        throw std::invalid_argument(condition.error());
    }
    Evaluation const result = robotik::evaluate(condition.value(), metrics());
    if (!result.known)
    {
        return std::nullopt;
    }
    return result.value;
}
void Mission::storyQueries(std::vector<ConditionQuery>& p_queries) const
{
    using Arguments = std::vector<std::string>;
    auto boolean = [](bool p_value) { return p_value ? 1.0 : 0.0; };
    StorySpec const* story = &m_spec.story;
    // The arguments are checked on the description: the conditions of the
    // story itself are compiled before the story exists, and read 0 then.
    auto event = [story](std::string const& p_id)
    {
        if (std::ranges::none_of(story->events,
                                 [&](StoryEvent const& p_event)
                                 { return p_event.id == p_id; }))
        {
            throw std::invalid_argument("the story has no event '" + p_id +
                                        "'");
        }
    };
    auto actor = [this](std::string const& p_id)
    {
        EntityDesc const* spec = findEntity(m_cell.getDesc(), p_id);
        if (spec == nullptr || spec->type != EntityDesc::Type::Actor)
        {
            throw std::invalid_argument("'" + p_id +
                                        "' is no actor of the world");
        }
    };
    auto eventQuery = [this, event](char const* p_name, auto p_answer)
    {
        return ConditionQuery{
            p_name,
            1U,
            1U,
            [this, event, p_answer](
                Arguments const& p_args) -> std::optional<double>
            {
                event(p_args[0]);
                return m_story ? p_answer(*m_story, p_args[0]) : 0.0;
            }
        };
    };
    p_queries.push_back(
        eventQuery("event_started",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireStarts(p_id) > 0U); }));
    p_queries.push_back(
        eventQuery("event_running",
                   [boolean](Story const& p_story, std::string const& p_id)
                   {
                       EventPhase const phase = p_story.requirePhase(p_id);
                       return boolean(phase == EventPhase::Running ||
                                      phase == EventPhase::Delaying);
                   }));
    p_queries.push_back(
        eventQuery("event_done",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireCompletions(p_id) > 0U); }));
    p_queries.push_back(
        eventQuery("event_failed",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireFailures(p_id) > 0U); }));
    p_queries.push_back(
        eventQuery("event_cancelled",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireCancellations(p_id) > 0U); }));
    p_queries.push_back(eventQuery(
        "event_count",
        [](Story const& p_story, std::string const& p_id)
        { return static_cast<double>(p_story.requireCompletions(p_id)); }));
    p_queries.push_back(
        { "story_var",
          1U,
          1U,
          [this, story](Arguments const& p_args) -> std::optional<double>
          {
              auto const found = story->variables.find(p_args[0]);
              if (found == story->variables.end())
              {
                  throw std::invalid_argument("the story has no variable '" +
                                              p_args[0] + "'");
              }
              return m_story ? m_story->requireVariable(p_args[0])
                             : found->second;
          } });
    p_queries.push_back(
        { "said",
          2U,
          2U,
          [this, boolean](Arguments const& p_args) -> std::optional<double>
          {
              static_cast<void>(m_cell.requirePose(p_args[0]));
              return boolean(m_story && m_story->said(p_args[0], p_args[1]));
          } });
    auto actorQuery = [this, actor](char const* p_name, auto p_answer)
    {
        return ConditionQuery{
            p_name,
            1U,
            1U,
            [this, actor, p_answer](
                Arguments const& p_args) -> std::optional<double>
            {
                actor(p_args[0]);
                return m_story ? p_answer(*m_story, p_args[0]) : 0.0;
            }
        };
    };
    p_queries.push_back(
        actorQuery("speaking",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireSpeaking(p_id)); }));
    p_queries.push_back(
        actorQuery("shown",
                   [boolean](Story const& p_story, std::string const& p_id)
                   { return boolean(p_story.requireShown(p_id)); }));
    p_queries.push_back(
        actorQuery("actor_speed",
                   [](Story const& p_story, std::string const& p_id)
                   { return p_story.requireSpeed(p_id); }));
    p_queries.push_back(
        { "expression",
          2U,
          2U,
          [this, actor](Arguments const& p_args) -> std::optional<double>
          {
              actor(p_args[0]);
              return m_story ? m_story->expression(p_args[0], p_args[1]) : 0.0;
          } });
    // Where a target of the story is: a place, an entity, entity.frame.
    auto point = [this, story](std::string const& p_target)
    {
        if (auto const place = story->places.find(p_target);
            place != story->places.end())
        {
            return place->second;
        }
        return m_cell.requirePose(p_target).position;
    };
    p_queries.push_back(
        { "at",
          2U,
          3U,
          [this, point, boolean](
              Arguments const& p_args) -> std::optional<double>
          {
              Vector3 const a = m_cell.requirePose(p_args[0]).position;
              Vector3 const b = point(p_args[1]);
              double tolerance = 0.5;
              if (p_args.size() == 3U)
              {
                  try
                  {
                      tolerance = std::stod(p_args[2]);
                  }
                  catch (std::exception const&)
                  {
                      throw std::invalid_argument("(at a b tolerance): '" +
                                                  p_args[2] + "' is no number");
                  }
              }
              return boolean(std::hypot(b.x - a.x, b.y - a.y) <= tolerance);
          } });
    p_queries.push_back(
        { "heading_error",
          2U,
          2U,
          [this, point](Arguments const& p_args) -> std::optional<double>
          {
              Pose const a = m_cell.requirePose(p_args[0]);
              Vector3 const b = point(p_args[1]);
              double const toward =
                  std::atan2(b.y - a.position.y, b.x - a.position.x);
              return std::abs(std::remainder(toward - yaw(a.rotation).value(),
                                             2.0 * 3.14159265358979323846));
          } });
}
} // namespace robotik
