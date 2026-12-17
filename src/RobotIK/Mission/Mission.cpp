// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Common/SExpression.hpp"
#include "RobotIK/Mission/Story/Story.hpp"
#include "RobotIK/Mission/Story/StoryQueries.hpp"
#include "RobotIK/Mission/Story/StoryWorld.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/SceneView.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#define SKILL_PRIORITY 100
#define STOP_PRIORITY 1000
#define WORLD_MODEL_GATE_M 0.10
//! Height of the words of a robot above its base (m).
#define ROBOT_SPEECH_HEIGHT_M 1.0
//! A voice is the person of the beliefs within this distance (m).
#define SPEAKER_MATCH_M 1.0

namespace robotik
{

// ****************************************************************************
//! The world of the story of a mission: the actors are entities of its cell,
//! drawn by its view when it has one.
// ****************************************************************************
class MissionStoryWorld final: public StoryWorld
{
public:

    // ------------------------------------------------------------------------
    //! A view on the mission for one call of the story; cheap to build.
    //! @param p_mission The mission: its clock, its metrics, its cell.
    //! @param p_view What draws the actors, or null (headless).
    // ------------------------------------------------------------------------
    MissionStoryWorld(Mission& p_mission, SceneView* p_view)
        : m_mission(p_mission), m_view(p_view)
    {
    }

    // ------------------------------------------------------------------------
    //! @return The clock of the mission.
    // ------------------------------------------------------------------------
    [[nodiscard]] Seconds getTime() const override
    {
        return m_mission.cell().time();
    }

    // ------------------------------------------------------------------------
    //! @return The metrics of the mission, plugin metrics included.
    // ------------------------------------------------------------------------
    [[nodiscard]] Metrics getMetrics() const override
    {
        return m_mission.metrics();
    }

    // ------------------------------------------------------------------------
    //! @return The true pose of an entity or a frame of the cell.
    // ------------------------------------------------------------------------
    [[nodiscard]] Pose requirePose(std::string_view p_id) const override
    {
        return m_mission.cell().requirePose(p_id);
    }

    // ------------------------------------------------------------------------
    //! Moves the entity of the actor in the cell.
    // ------------------------------------------------------------------------
    void placeActor(std::string_view p_id,
                    Vector3 const& p_at,
                    Radians p_heading) override
    {
        // The actors hang from the Z-up frame of the world: their local pose
        // is the world one.
        m_mission.cell()
            .entity(p_id)
            .position(static_cast<float>(p_at.x),
                      static_cast<float>(p_at.y),
                      static_cast<float>(p_at.z))
            .rotation(compages::Quatf::fromAngleAxis(
                p_heading, compages::Vector3f(0.0F, 0.0F, 1.0F)));
    }

    // ------------------------------------------------------------------------
    //! Plays the clip in the view, if any.
    // ------------------------------------------------------------------------
    void animateActor(std::string_view p_id,
                      std::string const& p_clip,
                      Seconds p_fade,
                      bool p_loop,
                      LinearVelocity p_ground_speed) override
    {
        if (m_view != nullptr)
        {
            m_view->animate(m_mission.cell().entity(p_id),
                            p_clip,
                            p_fade,
                            p_loop,
                            p_ground_speed);
        }
    }

    // ------------------------------------------------------------------------
    //! Shows the sentence in the view, if any.
    // ------------------------------------------------------------------------
    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    Length p_above) override
    {
        if (m_view != nullptr)
        {
            m_view->say(m_mission.cell().entity(p_id), p_text, p_above);
        }
    }

    // ------------------------------------------------------------------------
    //! Shows the face expression in the view, if any.
    // ------------------------------------------------------------------------
    void setExpression(std::string_view p_id,
                       std::string const& p_name,
                       double p_weight) override
    {
        if (m_view != nullptr)
        {
            m_view->setExpression(
                m_mission.cell().entity(p_id), p_name, p_weight);
        }
    }

    // ------------------------------------------------------------------------
    //! Shows or hides the actor in the view, if any.
    // ------------------------------------------------------------------------
    void setShown(std::string_view p_id, bool p_shown) override
    {
        if (m_view != nullptr)
        {
            m_view->setShown(m_mission.cell().entity(p_id), p_shown);
        }
    }

private:

    //! The mission whose story plays.
    Mission& m_mission;
    //! What draws the actors, or null.
    SceneView* m_view;
};

// -----------------------------------------------------------------------------
//! The world, once the mission is checked against it: a story that names
//! what the world does not have stops the build before any robot.
static CellDesc checked(CellDesc p_desc, MissionSpec const& p_spec)
{
    robotik::require(validate(p_desc, p_spec));
    return p_desc;
}

// -----------------------------------------------------------------------------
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
    m_cell.setStartOfDay(m_spec.start_of_day);
    m_queries = missionQueries();
    m_team = m_cell.robots();
    m_cell_context.team = m_team;
    m_cell_context.devices = &m_cell.getDevices().robot();
    m_cell_context.id = m_cell.getDesc().id;
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        m_contexts.push_back(RobotContext{ m_cell_context, robot->robot() });
    }
    if (m_contexts.empty())
    {
        // A cell without robot (a station of sensors): the scenario logic
        // acts once per step with the devices of the cell, a robot without
        // joints. It is not in the team: no skill drives it.
        m_contexts.push_back(
            RobotContext{ m_cell_context, m_cell.getDevices().robot() });
    }
    connectPerception();

    // --- Where the beliefs about each prop come from. -----------------------
    bool const blind = m_cell.isBlind();
    // Beliefs a scenario logic adds itself follow the default level.
    m_any_sensed =
        fidelityOf(m_spec.perception, "", blind) == PerceptionFidelity::Sensed;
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

    if (m_spec.dialog)
    {
        m_dialog = std::make_unique<MissionDialog>(*m_spec.dialog);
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
        m_beliefs.setGate(Length(WORLD_MODEL_GATE_M));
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
    // After the scenario logic: the story may name its metrics and queries.
    bool const actors = std::ranges::any_of(
        m_cell.getDesc().entities,
        [](EntityDesc const& p_entity) noexcept
        { return p_entity.type == EntityDesc::Type::Actor; });
    bool const user = m_dialog && !m_dialog->getSpec().user.empty();
    if (actors || user || !m_spec.story.events.empty())
    {
        m_story = std::make_unique<Story>(
            m_spec.story,
            m_cell.getDesc(),
            [this](std::string_view p_text)
            { return compileCondition(p_text, vocabulary()); },
            m_story_actions);
    }
    reset();
}

Mission::~Mission() = default;

// -----------------------------------------------------------------------------
MissionDialog& Mission::dialog()
{
    if (!m_dialog)
    {
        throw std::logic_error("Mission::dialog: the scenario has no "
                               "dialog: section");
    }
    return *m_dialog;
}

// -----------------------------------------------------------------------------
void Mission::sayAs(std::string_view p_actor, std::string p_text)
{
    if (!m_story || !m_story->isActor(p_actor))
    {
        throw std::invalid_argument("Mission::sayAs: no actor '" +
                                    std::string(p_actor) + "' in the story");
    }
    // Numbered: (said actor typed_2) names each sentence.
    std::size_t count = 1U;
    for (Utterance const& said : m_story->utterances())
    {
        count +=
            said.speaker == p_actor && said.id.starts_with("typed_") ? 1U : 0U;
    }
    m_story->addUtterance(Utterance{ m_cell.time(),
                                     std::string(p_actor),
                                     "typed_" + std::to_string(count),
                                     std::move(p_text),
                                     {},
                                     {},
                                     {} });
}

// -----------------------------------------------------------------------------
void Mission::addStoryAction(CustomStoryAction p_action)
{
    if (m_story)
    {
        throw std::logic_error(
            "addStoryAction('" + p_action.keyword +
            "'): the story is built; add it in ScenarioLogic::setup");
    }
    if (std::ranges::find(STORY_KEYWORDS, p_action.keyword) !=
            STORY_KEYWORDS.end() ||
        std::ranges::find(m_story_actions,
                          p_action.keyword,
                          &CustomStoryAction::keyword) != m_story_actions.end())
    {
        throw std::invalid_argument("the story already has an action '" +
                                    p_action.keyword + "'");
    }
    if (p_action.keyword.empty() || !p_action.play)
    {
        throw std::invalid_argument(
            "a story action needs a keyword and a play function");
    }
    m_story_actions.push_back(std::move(p_action));
}

// -----------------------------------------------------------------------------
void Mission::connectPerception()
{
    // The cameras of the robots and of the cell, with what carries them.
    std::vector<RobotRuntime*> carriers;
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        carriers.push_back(robot.get());
    }
    carriers.push_back(&m_cell.getDevices());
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
            camera->onFrame(
                [this, &runtime, camera](CameraFrame const& p_frame)
                {
                    m_detection_camera = camera;
                    Detections const& detections =
                        m_perception.process(p_frame);
                    // The frame is in the base frame of its carrier; the
                    // beliefs in the base frame of a robot alone, or in
                    // the world frame with several robots.
                    if (m_team.size() == 1U &&
                        &runtime.robot() == m_team.front())
                    {
                        m_beliefs.update(detections);
                        return;
                    }
                    Detections lifted = detections;
                    lifted.camera = beliefFrame(*this).inverse() *
                                    runtime.robot().getBase().pose *
                                    lifted.camera;
                    m_beliefs.update(lifted);
                });
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::reset(Seed p_seed)
{
    m_seed = p_seed;
    m_controller_stopped = false;
    m_ticked = false;
    m_last_tick = Seconds{};
    m_stalled_steps = 0U;

    m_cell.getResources().restoreAll();
    m_scheduler->reset();
    m_detection_camera = nullptr;
    m_faults.reset(p_seed.derive("faults"));
    m_perception_random = Random(p_seed.derive("perception"));

    m_cell.reset(p_seed);

    // The robot only knows the nominal layout (in its base frame); the true
    // positions are randomized by the cell.
    Pose const to_base = trueBeliefFrame().inverse();
    m_beliefs.clear();
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            m_beliefs.add(entity.id,
                          to_base *
                              m_cell.requireDescribedPose(entity.id).position,
                          entity.shape->size);
        }
    }
    if (m_story)
    {
        MissionStoryWorld world(*this, m_view);
        m_story->reset(world, p_seed);
    }
    m_heard = 0U;
    m_user_said = 0U;

    loadTree();
    if (m_dialog)
    {
        // Back to the planner of the scenario: no request yet.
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
    if (m_executor)
    {
        m_executor->reset(p_seed);
    }
    if (m_grafcet)
    {
        m_grafcet->reset();
    }
    if (m_logic != nullptr)
    {
        m_logic->reset(*this, p_seed);
    }
}

// -----------------------------------------------------------------------------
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
    Seconds const before = m_cell.time();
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
        setTime(before, elapsed);
        if (m_executor && !m_controller_stopped)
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
        MissionStoryWorld world(*this, m_view);
        m_story->step(world, p_dt);
    }
    playUser();
    hear();
    if (m_dialog)
    {
        m_dialog->step(*this);
    }
    if (m_logic != nullptr)
    {
        // The robot side sees the time after the physics step, like status,
        // and the duration of that step as the clock measured it.
        setTime(m_cell.time(), m_cell.time() - before);
        // Each robot acts with its own context: no robot is the default.
        for (RobotContext& context : m_contexts)
        {
            m_logic->act(context, p_dt);
        }
        m_logic->simulate(m_cell, p_dt);
        m_logic->observe(std::as_const(*this), p_dt);
        if (m_tree == nullptr && m_executor == nullptr &&
            m_grafcet == nullptr && m_dialog == nullptr)
        {
            // A failure of one robot ends the run; a success needs all.
            std::size_t successes = 0U;
            for (RobotContext const& context : m_contexts)
            {
                Status const status = m_logic->status(context);
                if (status == Status::FAILURE)
                {
                    m_status = Status::FAILURE;
                    break;
                }
                successes += status == Status::SUCCESS ? 1U : 0U;
            }
            if (m_status != Status::FAILURE && successes == m_contexts.size())
            {
                m_status = Status::SUCCESS;
            }
        }
    }
}

// -----------------------------------------------------------------------------
//! True when something can still see: no sensor at all, or one of some
//! robot works.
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

// -----------------------------------------------------------------------------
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
            m_beliefs.place(entity.id,
                            to_base * m_cell.requirePose(entity.id).position,
                            m_cell.time());
        }
    }
}

// -----------------------------------------------------------------------------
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
                        Utterance{ sentence.time,
                                   runtime->robot().getId(),
                                   std::move(sentence.id),
                                   std::move(sentence.text),
                                   std::move(sentence.to),
                                   std::move(sentence.tells),
                                   std::move(sentence.asks) });
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::hear()
{
    if (!m_story)
    {
        return;
    }
    // A perfect transcript of the sentences said within range (a mock of
    // speech recognition, see Microphone.hpp), with their meaning when the
    // scenario asks for it (hearing: meaning). A recognizer gives the words
    // of a person when the sentence ends: the sentences wait, in order,
    // while their actor still speaks.
    std::vector<Utterance> const& said = m_story->utterances();
    for (; m_heard < said.size(); ++m_heard)
    {
        Utterance const& sentence = said[m_heard];
        if (sentence.speaker == USER_SPEAKER)
        {
            hearUser(sentence);
            continue;
        }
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
        for (WorldPerson const& person : m_beliefs.persons())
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
                    Microphone::Heard heard{
                        sentence.time, speaker, sentence.id, sentence.text,
                        sentence.to,   {},      {}
                    };
                    if (m_spec.hearing == HearingFidelity::Meaning)
                    {
                        heard.tells = sentence.tells;
                        heard.asks = sentence.asks;
                    }
                    ear->hear(std::move(heard));
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::hearUser(Utterance const& p_sentence)
{
    // The person of dialog.user has no body: the microphones of the robot
    // that talks hear every word, at any distance.
    RobotRuntime& runtime = m_cell.requireRuntime(m_dialog->m_robot);
    SensorSet& sensors = runtime.getSensors();
    for (std::size_t i = 0; i < sensors.countDevices(); ++i)
    {
        auto* ear = dynamic_cast<Microphone*>(&sensors[i]);
        if (ear != nullptr && sensors.isAvailable(i))
        {
            ear->hear(Microphone::Heard{ p_sentence.time,
                                         std::string(USER_SPEAKER),
                                         p_sentence.id,
                                         p_sentence.text,
                                         p_sentence.to,
                                         {},
                                         {} });
        }
    }
}

// -----------------------------------------------------------------------------
void Mission::playUser()
{
    if (!m_dialog || m_story == nullptr)
    {
        return;
    }
    std::vector<std::string> const& lines = m_dialog->getSpec().user;
    if (m_user_said >= lines.size())
    {
        return;
    }
    // The first sentence at the start; each next one when the robot asked
    // a question, or when it has nothing left to do for the last one.
    if (m_user_said > 0U && !m_dialog->isWaitingForAnswer() &&
        !m_dialog->isIdle(*this))
    {
        return;
    }
    m_story->addUtterance(Utterance{ m_cell.time(),
                                     std::string(USER_SPEAKER),
                                     "user_" + std::to_string(m_user_said + 1U),
                                     lines[m_user_said],
                                     m_dialog->m_robot,
                                     {},
                                     {} });
    ++m_user_said;
}

// -----------------------------------------------------------------------------
bool Mission::isDialogDone() const
{
    if (!m_dialog || m_dialog->getSpec().user.empty() ||
        m_user_said < m_dialog->getSpec().user.size())
    {
        return false;
    }
    // A question nobody will answer ends the run as well.
    return m_dialog->isIdle(*this) || m_dialog->isWaitingForAnswer();
}

// -----------------------------------------------------------------------------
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
        auto const found = m_perception_levels.find(entity.id);
        PerceptionFidelity const level = found != m_perception_levels.end()
                                             ? found->second
                                             : PerceptionFidelity::Sensed;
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
                m_beliefs.observePerson(entity.id,
                                        to_base * truth,
                                        1.0F,
                                        m_cell.time(),
                                        BeliefSource::Truth);
            }
            else
            {
                m_beliefs.place(entity.id,
                                to_base * truth,
                                m_cell.time(),
                                BeliefSource::Truth);
            }
            continue;
        }
        // Noisy truth: in range of a robot, not missed, with noise.
        bool near = false;
        for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
        {
            near = near || norm(truth - robot->getTrueBase().pose.position) <=
                               noise.range.value();
        }
        if (!near || m_perception_random.chance(noise.dropout))
        {
            continue;
        }
        truth.x = m_perception_random.normal(truth.x, noise.sigma.value());
        truth.y = m_perception_random.normal(truth.y, noise.sigma.value());
        truth.z = m_perception_random.normal(truth.z, noise.sigma.value());
        if (actor)
        {
            m_beliefs.observePerson(entity.id,
                                    to_base * truth,
                                    1.0F,
                                    m_cell.time(),
                                    BeliefSource::NoisyTruth);
        }
        else
        {
            m_beliefs.place(entity.id,
                            to_base * truth,
                            m_cell.time(),
                            BeliefSource::NoisyTruth);
        }
    }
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
    return m_cell.requireQuery(p_name, p_args);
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
              if (WorldPerson const* person = m_beliefs.findPerson(p_args[0]))
              {
                  if (m_cell.time() - person->seen > m_spec.perception.max_age)
                  {
                      return std::nullopt;
                  }
                  return norm(robotik::beliefFrame(*this) * person->position -
                              truth.position);
              }
              WorldObject const* belief = m_beliefs.find(p_args[0]);
              if (belief == nullptr || !observed(*belief) ||
                  m_cell.time() - belief->seen > m_spec.perception.max_age)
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
              return norm(robotik::beliefFrame(*this) * belief->position -
                          truth.position);
          } });
    queries.push_back(inputQuery(m_spec.inputs));
    std::vector<ConditionQuery> const story_queries = storyQueries(
        m_spec.story,
        m_cell.getDesc(),
        [this]() noexcept { return static_cast<Story const*>(m_story.get()); },
        [this](std::string_view p_id) { return m_cell.requirePose(p_id); });
    queries.insert(queries.end(), story_queries.begin(), story_queries.end());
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
    std::vector<PlanningEntity> entities;
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        entities.push_back({ entity.id, entity.kind });
    }
    auto executor = std::make_unique<PlanExecutor>(
        p_spec, entities, m_planning, m_spec.id, *m_factory, *m_scheduler);
    executor->clock(treeClock());
    executor->maxAge(m_spec.perception.max_age);
    executor->reset(m_seed);
    m_executor = std::move(executor);
    m_spec.controller.planner = std::move(p_spec);
    m_status = Status::IDLE;
    m_controller_stopped = false;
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
    m_scheduler->request(p_skill);
    Seconds const end = m_cell.time() + p_limit;
    for (;;)
    {
        SkillState const state = m_scheduler->state(p_skill);
        bool const over = state == SkillState::Succeeded ||
                          state == SkillState::Failed ||
                          state == SkillState::Cancelled;
        if (over || m_cell.time() >= end)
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
    Seconds const end = m_cell.time() + p_limit;
    while (m_status != Status::SUCCESS && m_status != Status::FAILURE &&
           m_cell.time() < end)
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

    // Home and Stop of each robot; "left.Home" when the world has several.
    SkillScheduler& skills = *m_scheduler;
    for (std::unique_ptr<RobotRuntime> const& robot : m_cell.runtimes())
    {
        ActuatorSet const& actuators = robot->robot().getActuators();
        std::string const scope = m_cell.runtimes().size() > 1U
                                      ? robot->robot().getId() + "."
                                      : std::string();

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
        Seconds(std::fmod(m_cell.getTimeOfDay().value() -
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
Pose Mission::trueBeliefFrame() const
{
    return m_cell.runtimes().size() == 1U ? m_cell.runtime().getTrueBase().pose
                                          : Pose{ Vector3::ZERO, Quaternion{} };
}
// -----------------------------------------------------------------------------
RobotContext& Mission::requireContext(std::string_view p_id)
{
    if (p_id.empty())
    {
        // The only robot: the cell refuses an implicit one among several.
        p_id = m_cell.robot().getId();
    }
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
// -----------------------------------------------------------------------------
//! Adds to @p p_texts the name of each @c Condition of a tree written as a
//! condition text: it starts with a parenthesis.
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
        std::chrono::duration<double> const elapsed(m_cell.time().value());
        return std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                elapsed));
    };
}
// -----------------------------------------------------------------------------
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
        p_robot.empty() ? &m_cell.runtime() : m_cell.findRuntime(p_robot);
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

// -----------------------------------------------------------------------------
Metrics Mission::metrics() const
{
    Metrics metrics;
    metrics.set("time", m_cell.time().value());
    metrics.set("time_of_day", m_cell.getTimeOfDay().value());
    metrics.set("controller.success", m_status == Status::SUCCESS ? 1.0 : 0.0);
    for (RobotRuntime const* runtime : m_cell.runtimes())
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
    if (m_grafcet)
    {
        metrics.set("grafcet.firings",
                    static_cast<double>(m_grafcet->countFirings()));
    }
    if (m_logic != nullptr)
    {
        m_logic->measure(*this, metrics);
    }
    if (ExternalWorld const* external = m_cell.external())
    {
        for (std::string const& name :
             m_cell.getDesc().physics.external_metrics)
        {
            metrics.set(name, external->getValue(name));
        }
    }
    return metrics;
}
// -----------------------------------------------------------------------------
ConditionVocabulary Mission::vocabulary() const
{
    ConditionVocabulary vocabulary;
    Metrics const table = metrics();
    vocabulary.metrics.assign(table.names().begin(), table.names().end());
    // The queries the other simulator answers come first: the compiler takes
    // the first query of a name.
    if (ExternalWorld const* external = m_cell.external())
    {
        for (std::string const& name :
             m_cell.getDesc().physics.external_queries)
        {
            vocabulary.queries.push_back(ConditionQuery{
                name,
                0U,
                SIZE_MAX,
                [external, name](std::vector<std::string> const& p_args)
                {
                    std::string term = "(" + name;
                    for (std::string const& arg : p_args)
                    {
                        term += " " + arg;
                    }
                    return std::optional<double>(
                        external->getValue(term + ")"));
                } });
        }
    }
    std::vector<ConditionQuery> const& cell = m_cell.getQueries();
    vocabulary.queries.insert(
        vocabulary.queries.end(), cell.begin(), cell.end());
    vocabulary.queries.insert(
        vocabulary.queries.end(), m_queries.begin(), m_queries.end());
    return vocabulary;
}
// -----------------------------------------------------------------------------
Pose beliefFrame(Mission const& p_mission)
{
    RoboticCell const& cell = p_mission.cell();
    return cell.runtimes().size() == 1U ? cell.robot().getBase().pose
                                        : Pose{ Vector3::ZERO, Quaternion{} };
}

// -----------------------------------------------------------------------------
PerceptionFidelity perceptionOf(Mission const& p_mission, std::string_view p_id)
{
    RoboticCell const& cell = p_mission.cell();
    EntityDesc const* entity = findEntity(cell.getDesc(), p_id);
    if (entity == nullptr || (entity->type != EntityDesc::Type::Prop &&
                              entity->type != EntityDesc::Type::Actor))
    {
        return PerceptionFidelity::Sensed;
    }
    return fidelityOf(p_mission.getSpec().perception, p_id, cell.isBlind());
}

// -----------------------------------------------------------------------------
bool hasOracle(Mission const& p_mission)
{
    for (EntityDesc const& entity : p_mission.cell().getDesc().entities)
    {
        if (perceptionOf(p_mission, entity.id) != PerceptionFidelity::Sensed)
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
std::string perceptionSummary(Mission const& p_mission)
{
    // The level of most props, then the exceptions: "truth, red_cube: sensed".
    MissionSpec const& spec = p_mission.getSpec();
    RoboticCell const& cell = p_mission.cell();
    std::map<PerceptionFidelity, int> count;
    for (EntityDesc const& entity : cell.getDesc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop ||
            entity.type == EntityDesc::Type::Actor)
        {
            ++count[perceptionOf(p_mission, entity.id)];
        }
    }
    if (count.empty())
    {
        return toString(spec.perception.fidelity);
    }
    // Ties go to the default level of the description.
    PerceptionFidelity main = spec.perception.fidelity;
    for (auto const& [level, n] : count)
    {
        main = n > count[main] ? level : main;
    }
    std::string text = toString(main);
    // In the order of the world file, as before.
    for (EntityDesc const& entity : cell.getDesc().entities)
    {
        if ((entity.type == EntityDesc::Type::Prop ||
             entity.type == EntityDesc::Type::Actor) &&
            perceptionOf(p_mission, entity.id) != main)
        {
            text += ", " + entity.id + ": " +
                    toString(perceptionOf(p_mission, entity.id));
        }
    }
    // A microphone hears the words of the story: a mock of the recognizer,
    // and of the understanding with the hearing "meaning".
    for (RobotRuntime const* runtime : cell.runtimes())
    {
        if (runtime->getSensors().findFirst<Microphone>() != nullptr)
        {
            text += spec.hearing == HearingFidelity::Meaning
                        ? ", microphones: perfect transcript and meaning"
                        : ", microphones: perfect transcript";
            break;
        }
    }
    return text;
}

} // namespace robotik
