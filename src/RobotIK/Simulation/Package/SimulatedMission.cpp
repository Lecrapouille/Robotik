// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Story/StoryQueries.hpp"
#include "RobotIK/Simulation/Story/StoryWorld.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

//! Height of the words of a robot above its base (m).
#define ROBOT_SPEECH_HEIGHT_M 1.0
//! A voice is the person of the beliefs within this distance (m).
#define SPEAKER_MATCH_M 1.0

namespace robotik
{

// ****************************************************************************
//! The world of the story of a mission: the actors are entities of its cell.
//! What they do is written on them as data (@ref ecs::ActorState,
//! @ref ecs::Speech); a view that watches draws it.
// ****************************************************************************
class MissionStoryWorld final: public StoryWorld
{
public:

    // ------------------------------------------------------------------------
    //! A view on the mission for one call of the story; cheap to build.
    //! @param p_mission The mission: its clock, its metrics, its cell.
    // ------------------------------------------------------------------------
    explicit MissionStoryWorld(SimulatedMission& p_mission) : m_mission(p_mission) {}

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
    //! Writes the clip in the state of the actor: a view plays it.
    // ------------------------------------------------------------------------
    void animateActor(std::string_view p_id,
                      std::string const& p_clip,
                      Seconds p_fade,
                      bool p_loop,
                      LinearVelocity p_ground_speed) override
    {
        ecs::ActorState& state = stateOf(p_id);
        state.clip = p_clip;
        state.fade = p_fade;
        state.loop = p_loop;
        state.ground_speed = p_ground_speed;
    }

    // ------------------------------------------------------------------------
    //! Writes the sentence on the actor: a view shows it in a bubble.
    // ------------------------------------------------------------------------
    void showSpeech(std::string_view p_id,
                    std::string const& p_text,
                    Length p_above) override
    {
        m_mission.cell().entity(p_id).set(ecs::Speech{ p_text, p_above });
    }

    // ------------------------------------------------------------------------
    //! Writes the face expression in the state of the actor.
    // ------------------------------------------------------------------------
    void setExpression(std::string_view p_id,
                       std::string const& p_name,
                       double p_weight) override
    {
        ecs::ActorState& state = stateOf(p_id);
        state.expression = p_name;
        state.expression_weight = p_weight;
    }

    // ------------------------------------------------------------------------
    //! Shows or hides the actor: written in its state.
    // ------------------------------------------------------------------------
    void setShown(std::string_view p_id, bool p_shown) override
    {
        stateOf(p_id).shown = p_shown;
    }

private:

    // -----------------------------------------------------------------------------
    //! @return The state of an actor, made at the first call.
    ecs::ActorState& stateOf(std::string_view p_id)
    {
        compages::world::Entity entity = m_mission.cell().entity(p_id);
        if (auto* state = entity.find<ecs::ActorState>())
        {
            return *state;
        }
        entity.set(ecs::ActorState{});
        return entity.get<ecs::ActorState>();
    }

    //! The mission whose story plays.
    SimulatedMission& m_mission;
};

// -----------------------------------------------------------------------------
//! The world, once the mission is checked against it: a story that names
//! what the world does not have stops the build before any robot.
static CellDesc checked(CellDesc p_desc, SimulatedMissionSpec const& p_spec)
{
    robotik::require(validate(p_desc, p_spec));
    return p_desc;
}

// -----------------------------------------------------------------------------
SimulatedMissionCell::SimulatedMissionCell(compages::world::World& p_world,
                                           CellDesc p_desc,
                                           SimulatedMissionSpec p_spec)
    : m_cell(p_world, checked(std::move(p_desc), p_spec)),
      m_simulated(std::move(p_spec))
{
}

// -----------------------------------------------------------------------------
//! What the planner and the dialog may name: every entity of the world,
//! with its kind and its words.
static std::vector<PlanningEntity> namedEntities(CellDesc const& p_desc)
{
    std::vector<PlanningEntity> entities;
    for (EntityDesc const& entity : p_desc.entities)
    {
        entities.push_back({ entity.id, entity.kind, entity.words });
    }
    return entities;
}

// -----------------------------------------------------------------------------
SimulatedMission::SimulatedMission(compages::world::World& p_world,
                                   CellDesc p_desc,
                                   SimulatedMissionSpec p_spec,
                                   ScenarioLogic* p_logic)
    : SimulatedMissionCell(p_world, std::move(p_desc), std::move(p_spec)),
      Mission(m_cell,
              static_cast<MissionSpec const&>(m_simulated),
              namedEntities(m_cell.getDesc()),
              m_cell.getDesc().id),
      m_logic(p_logic),
      m_faults(m_simulated.faults, m_simulated.random_faults)
{
    // --- Where the beliefs about each prop come from. -----------------------
    MissionSpec const& spec = getSpec();
    // Beliefs a scenario logic adds itself follow the default level.
    m_any_sensed = fidelityOf(spec.perception, "") == PerceptionFidelity::Sensed;
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type != EntityDesc::Type::Prop &&
            entity.type != EntityDesc::Type::Actor)
        {
            continue;
        }
        PerceptionFidelity const level =
            fidelityOf(spec.perception, entity.id);
        m_perception_levels[entity.id] = level;
        m_perception_mock = m_perception_mock || level != PerceptionFidelity::Sensed;
        m_any_sensed = m_any_sensed || level == PerceptionFidelity::Sensed;
    }
    useBeliefGate(m_any_sensed);
    m_simulation_queries = simulationQueries();

    // The scenario logic adds its skills, detectors and dressing; it may also
    // tune the physics or plug its own backend, built just after.
    addStoryAction(moveObject());
    if (m_logic != nullptr)
    {
        m_logic->setup(*this);
    }
    // Pictures only for a sensed level, whatever the host: a window never
    // changes what the robot perceives. The cameras with a source of their
    // own (given by the setup above) are real or procedural: not drawn. A
    // view attached to the feed gives the others their pictures.
    if (m_any_sensed)
    {
        m_cell.feedCameras();
    }
    m_cell.connect();
    start();
}

SimulatedMission::~SimulatedMission() = default;

// -----------------------------------------------------------------------------
void SimulatedMission::started()
{
    // After the scenario logic and the controller: the story may name their
    // metrics and queries.
    bool const actors = std::ranges::any_of(
        m_cell.getDesc().entities,
        [](EntityDesc const& p_entity) noexcept
        { return p_entity.type == EntityDesc::Type::Actor; });
    MissionDialog const* dialog = findDialog();
    bool const user = dialog != nullptr && !dialog->getSpec().user.empty();
    if (actors || user || !m_simulated.story.events.empty())
    {
        m_story = std::make_unique<Story>(
            m_simulated.story,
            m_cell.getDesc(),
            [this](std::string_view p_text)
            { return compileCondition(p_text, vocabulary()); },
            m_story_actions);
    }
}

// -----------------------------------------------------------------------------
void SimulatedMission::sayAs(std::string_view p_actor, std::string p_text)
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
//! Where @c move_object puts its object: an entity, or the numbers of a point.
static Result<std::variant<std::string, std::vector<double>>>
moveTarget(ConfigNode const& p_to)
{
    if (p_to.isScalar())
    {
        return std::variant<std::string, std::vector<double>>(p_to.scalar());
    }
    std::vector<double> numbers;
    for (ConfigNode const& item : p_to.items())
    {
        std::optional<double> const number = item.asNumber();
        if (!number)
        {
            return failure("move_object: 'to' is an entity, [x, y] or "
                           "[x, y, z]");
        }
        numbers.push_back(*number);
    }
    if (numbers.size() != 2U && numbers.size() != 3U)
    {
        return failure("move_object: 'to' is an entity, [x, y] or [x, y, z]");
    }
    return std::variant<std::string, std::vector<double>>(std::move(numbers));
}

// -----------------------------------------------------------------------------
CustomStoryAction SimulatedMission::moveObject()
{
    auto isProp = [this](std::string const& p_id)
    {
        auto const& entities = m_cell.getDesc().entities;
        auto const found = std::ranges::find(entities, p_id, &EntityDesc::id);
        return found != entities.end() && found->type == EntityDesc::Type::Prop;
    };
    return {
        .keyword = "move_object",
        .check = [this, isProp](ConfigNode const& p_options) -> Result<void>
        {
            ROBOTIK_TRY(p_options.checkKeys({ "object", "to" }, "move_object"));
            std::string const object = p_options.text("object");
            if (!isProp(object))
            {
                return failure("move_object: '" + object +
                               "' is not an object of the world");
            }
            std::variant<std::string, std::vector<double>> to;
            ROBOTIK_TRY_ASSIGN(to, moveTarget(p_options.at("to")));
            if (auto const* const entity = std::get_if<std::string>(&to);
                entity != nullptr && !m_cell.entity(*entity))
            {
                return failure("move_object: 'to': no entity '" + *entity +
                               "'");
            }
            return success();
        },
        .play =
            [this](CustomStoryAction::Step const& p_step)
        {
            compages::world::Entity object =
                m_cell.entity(p_step.options.text("object"));
            auto const to = require(moveTarget(p_step.options.at("to")));
            auto at = object.position();
            if (auto const* const entity = std::get_if<std::string>(&to))
            {
                Vector3 const place = m_cell.requirePose(*entity).position;
                at.x = static_cast<float>(place.x);
                at.y = static_cast<float>(place.y);
            }
            else
            {
                auto const& numbers = std::get<std::vector<double>>(to);
                at.x = static_cast<float>(numbers[0]);
                at.y = static_cast<float>(numbers[1]);
                at.z = numbers.size() == 3U ? static_cast<float>(numbers[2])
                                            : at.z;
            }
            object.position(at);
            return StoryOutcome::Done;
        }
    };
}

// -----------------------------------------------------------------------------
void SimulatedMission::addStoryAction(CustomStoryAction p_action)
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
void SimulatedMission::resetRobots(Seed p_seed)
{
    m_cell.reset(p_seed);
}

// -----------------------------------------------------------------------------
void SimulatedMission::reset(Seed p_seed)
{
    m_faults.reset(p_seed.derive("faults"));
    m_perception_random = Random(p_seed.derive("perception"));
    Mission::reset(p_seed);

    // The robot only knows the nominal layout (in the frame of its
    // beliefs); the true positions are randomized by the cell.
    Pose const to_base = trueBeliefFrame().inverse();
    for (EntityDesc const& entity : m_cell.getDesc().entities)
    {
        if (entity.type == EntityDesc::Type::Prop)
        {
            getBeliefs().add(
                entity.id,
                to_base * m_cell.requireDescribedPose(entity.id).position,
                entity.shape->size,
                entity.kind);
        }
    }
    if (m_story)
    {
        MissionStoryWorld world(*this);
        m_story->reset(world, p_seed);
    }
    m_heard = 0U;
    m_user_said = 0U;
    if (m_logic != nullptr)
    {
        m_logic->reset(*this, p_seed);
    }
}

// -----------------------------------------------------------------------------
Result<void> SimulatedMission::checkPictures() const
{
    std::vector<std::string> const unseen = m_cell.getFeed().findUnseen();
    if (unseen.empty())
    {
        return {};
    }
    std::string names;
    for (std::string const& name : unseen)
    {
        names += (names.empty() ? "'" : ", '") + name + "'";
    }
    return failure("camera " + names +
                   " needs rendered pictures (perception: sensed) and no view "
                   "draws them: run it with robotik-sim (--headless draws "
                   "offscreen), keep a view attached from the first step to "
                   "the end, or write perception.fidelity: truth");
}

// -----------------------------------------------------------------------------
void SimulatedMission::beforeDecide(Seconds p_now, Seconds p_elapsed)
{
    // At each step: a scenario that reads pictures never runs blind, even
    // when its view goes during the run. No allocation while every camera
    // has its source.
    robotik::require(checkPictures());
    m_faults.update(m_cell.getResources(), p_now, p_elapsed);
}

// -----------------------------------------------------------------------------
void SimulatedMission::afterMove()
{
    if (m_perception_mock)
    {
        perceiveTruth();
    }
}

// -----------------------------------------------------------------------------
void SimulatedMission::beforeListen(Seconds p_dt)
{
    // What the robots said joins what the actors say; then the actors play,
    // and the microphones hear the sentences of this step.
    speak();
    if (m_story)
    {
        MissionStoryWorld world(*this);
        m_story->step(world, p_dt);
    }
    playUser();
    hear();
}

// -----------------------------------------------------------------------------
void SimulatedMission::afterStep(Seconds p_dt, Seconds p_measured)
{
    if (m_logic == nullptr)
    {
        return;
    }
    // The robot side sees the time after the physics step, like status,
    // and the duration of that step as the clock measured it.
    setTime(m_cell.time(), p_measured);
    // Each robot acts with its own context: no robot is the default.
    for (RobotContext& context : getContexts())
    {
        m_logic->act(context, p_dt);
    }
    m_logic->simulate(m_cell, p_dt);
    m_logic->observe(std::as_const(*this), p_dt);
    if (hasController())
    {
        return;
    }
    // A failure of one robot ends the run; a success needs all.
    std::size_t successes = 0U;
    std::span<RobotContext> const contexts = getContexts();
    for (RobotContext const& context : contexts)
    {
        Status const status = m_logic->status(context);
        if (status == Status::FAILURE)
        {
            setStatus(Status::FAILURE);
            return;
        }
        successes += status == Status::SUCCESS ? 1U : 0U;
    }
    if (successes == contexts.size())
    {
        setStatus(Status::SUCCESS);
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
void SimulatedMission::observe()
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
            getBeliefs().place(entity.id,
                               to_base * m_cell.requirePose(entity.id).position,
                               m_cell.time());
        }
    }
}

// -----------------------------------------------------------------------------
void SimulatedMission::speak()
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
                if (compages::world::Entity robot = m_cell.entity(runtime->robot().getId()))
                {
                    robot.set(ecs::Speech{ sentence.text, Length(ROBOT_SPEECH_HEIGHT_M) });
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
void SimulatedMission::hear()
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
        for (WorldPerson const& person : getBeliefs().persons())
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
                    if (getSpec().hearing == HearingFidelity::Meaning)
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
void SimulatedMission::hearUser(Utterance const& p_sentence)
{
    // The person of dialog.user has no body: the microphones of the robot
    // that talks hear every word, at any distance.
    RobotRuntime& runtime = m_cell.requireRuntime(findDialog()->getRobot());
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
void SimulatedMission::playUser()
{
    if (findDialog() == nullptr || m_story == nullptr)
    {
        return;
    }
    std::vector<std::string> const& lines = findDialog()->getSpec().user;
    if (m_user_said >= lines.size())
    {
        return;
    }
    // The first sentence at the start; each next one when the robot asked
    // a question, or when it has nothing left to do for the last one.
    if (m_user_said > 0U && !findDialog()->isWaitingForAnswer() &&
        !findDialog()->isIdle(*this))
    {
        return;
    }
    m_story->addUtterance(Utterance{ m_cell.time(),
                                     std::string(USER_SPEAKER),
                                     "user_" + std::to_string(m_user_said + 1U),
                                     lines[m_user_said],
                                     findDialog()->getRobot(),
                                     {},
                                     {} });
    ++m_user_said;
}

// -----------------------------------------------------------------------------
bool SimulatedMission::isDialogDone() const
{
    if (findDialog() == nullptr || findDialog()->getSpec().user.empty() ||
        m_user_said < findDialog()->getSpec().user.size())
    {
        return false;
    }
    // The robot also goes back to its place.
    if (Agenda const* agenda = getDiagnostics().agenda;
        agenda != nullptr && !agenda->isDone() &&
        !findDialog()->isWaitingForAnswer())
    {
        return false;
    }
    // The last words are heard, and written in the story, at the next step.
    if (std::ranges::any_of(
            m_cell.robots(),
            [](Robot const* p_robot)
            {
                auto const* voice =
                    p_robot->getActuators().findFirst<Speaker>();
                return voice != nullptr && voice->hasSaid();
            }))
    {
        return false;
    }
    // A question nobody will answer ends the run as well.
    return findDialog()->isIdle(*this) || findDialog()->isWaitingForAnswer();
}

// -----------------------------------------------------------------------------
void SimulatedMission::perceiveTruth()
{
    // Same rule as the cameras: something must still be able to see.
    if (!canSee(m_cell, true))
    {
        return;
    }
    Pose const to_base = trueBeliefFrame().inverse();
    TruthNoise const& noise = getSpec().perception.noise;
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
                getBeliefs().observePerson(entity.id,
                                           to_base * truth,
                                           1.0F,
                                           m_cell.time(),
                                           BeliefSource::Truth);
            }
            else
            {
                getBeliefs().place(entity.id,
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
            getBeliefs().observePerson(entity.id,
                                       to_base * truth,
                                       1.0F,
                                       m_cell.time(),
                                       BeliefSource::NoisyTruth);
        }
        else
        {
            getBeliefs().place(entity.id,
                               to_base * truth,
                               m_cell.time(),
                               BeliefSource::NoisyTruth);
        }
    }
}

// -----------------------------------------------------------------------------
Pose SimulatedMission::trueBeliefFrame() const
{
    return m_cell.runtimes().size() == 1U && isInBaseFrame(getCellContext())
               ? m_cell.runtime().getTrueBase().pose
               : Pose{ Vector3::ZERO, Quaternion{} };
}
// -----------------------------------------------------------------------------
//! Answers a query, after checking the number of its arguments.
static std::optional<double> ask(ConditionQuery const& p_query,
                                 std::vector<std::string> const& p_args)
{
    if (p_args.size() < p_query.min_args || p_args.size() > p_query.max_args)
    {
        throw std::invalid_argument(
            "(" + p_query.name + " ...) takes " +
            std::to_string(p_query.min_args) +
            (p_query.min_args == p_query.max_args
                 ? ""
                 : " to " + std::to_string(p_query.max_args)) +
            " argument(s)");
    }
    return p_query.answer(p_args);
}

// -----------------------------------------------------------------------------
std::optional<double>
SimulatedMission::requireQuery(std::string_view p_name,
                               std::vector<std::string> const& p_args) const
{
    for (ConditionQuery const& query : getQueries())
    {
        if (query.name == p_name)
        {
            return ask(query, p_args);
        }
    }
    for (ConditionQuery const& query : m_simulation_queries)
    {
        if (query.name == p_name)
        {
            return ask(query, p_args);
        }
    }
    return m_cell.requireQuery(p_name, p_args);
}

// -----------------------------------------------------------------------------
std::vector<ConditionQuery> SimulatedMission::simulationQueries() const
{
    using Arguments = std::vector<std::string>;
    std::vector<ConditionQuery> queries;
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
                      getBeliefs().findPerson(p_args[0]))
              {
                  if (m_cell.time() - person->seen >
                      getSpec().perception.max_age)
                  {
                      return std::nullopt;
                  }
                  return norm(robotik::beliefFrame(*this) * person->position -
                              truth.position);
              }
              WorldObject const* belief = getBeliefs().find(p_args[0]);
              if (belief == nullptr || !observed(*belief) ||
                  m_cell.time() - belief->seen > getSpec().perception.max_age)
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
    std::vector<ConditionQuery> const story_queries = storyQueries(
        m_simulated.story,
        m_cell.getDesc(),
        [this]() noexcept { return static_cast<Story const*>(m_story.get()); },
        [this](std::string_view p_id) { return m_cell.requirePose(p_id); });
    queries.insert(queries.end(), story_queries.begin(), story_queries.end());
    return queries;
}

// -----------------------------------------------------------------------------
Trajectory SimulatedMission::requireTrajectory(std::string_view p_name,
                                               std::string_view p_robot) const
{
    auto const found = getSpec().trajectories.find(p_name);
    if (found == getSpec().trajectories.end())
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
void SimulatedMission::measure(Metrics& p_metrics) const
{
    Metrics& metrics = p_metrics;
    Mission::measure(metrics);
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
}

// -----------------------------------------------------------------------------
ConditionVocabulary SimulatedMission::vocabulary() const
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
    std::vector<ConditionQuery> const& mission = getQueries();
    vocabulary.queries.insert(
        vocabulary.queries.end(), mission.begin(), mission.end());
    vocabulary.queries.insert(vocabulary.queries.end(),
                              m_simulation_queries.begin(),
                              m_simulation_queries.end());
    return vocabulary;
}

// -----------------------------------------------------------------------------
PerceptionFidelity perceptionOf(SimulatedMission const& p_mission,
                                std::string_view p_id)
{
    RoboticCell const& cell = p_mission.cell();
    EntityDesc const* entity = findEntity(cell.getDesc(), p_id);
    if (entity == nullptr || (entity->type != EntityDesc::Type::Prop &&
                              entity->type != EntityDesc::Type::Actor))
    {
        return PerceptionFidelity::Sensed;
    }
    return fidelityOf(p_mission.getSpec().perception, p_id);
}

// -----------------------------------------------------------------------------
bool hasPerceptionMock(SimulatedMission const& p_mission)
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
std::string perceptionSummary(SimulatedMission const& p_mission)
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
