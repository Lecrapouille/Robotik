// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "PerceptionMock.hpp"
#include "StoryStage.hpp"
#include "StoryTalk.hpp"

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Story/StoryQueries.hpp"
#include "RobotIK/Simulation/Story/StoryWorld.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace robotik
{

// -----------------------------------------------------------------------------
void Simulation::configure()
{
    MissionSpec const& spec = m_mission.spec();
    for (auto const& robot : m_cell.runtimes())
    {
        robot->setLocalization(spec.localization);
    }
    m_cell.setStartOfDay(spec.start_of_day);
    m_mission.useBeliefGate(m_perception->isAnySensed());
    m_simulation_queries = simulationQueries();

    // The scenario logic adds its skills, detectors and dressing; it may also
    // tune the physics or plug its own backend, built just after.
    addStoryAction(moveObject(m_cell));
    if (m_logic != nullptr)
    {
        // The mission sets up, resets and calls the robot side, as on real
        // robots; the side of the world comes from here.
        m_mission.useLogic(*m_logic);
        m_logic->setup(*this);
    }
    // Pictures only for a sensed level, whatever the host: a window never
    // changes what the robot perceives. The cameras with a source of their
    // own (given by the setup above) are real or procedural: not drawn. A
    // view attached to the feed gives the others their pictures.
    if (m_perception->isAnySensed())
    {
        m_cell.feedCameras();
    }
    robotik::require(m_cell.activate());
    m_mission.prepare();
    buildStory();
    // The first episode starts as the next ones.
    reset();
}

// -----------------------------------------------------------------------------
void Simulation::buildStory()
{
    // After the scenario logic, which may declare resources (a belt).
    robotik::require(m_faults.check(m_cell.resources()));
    // After the scenario logic and the controller: the story may name their
    // metrics and queries.
    bool const actors = std::ranges::any_of(
        m_cell.desc().entities,
        [](EntityDesc const& p_entity) noexcept
        { return p_entity.type == EntityDesc::Type::Actor; });
    MissionDialog const* dialog = m_mission.findDialog();
    bool const user = dialog != nullptr && !dialog->spec().user.empty();
    if (actors || user || !m_scenario.story.events.empty())
    {
        m_story = std::make_unique<Story>(
            m_scenario.story,
            m_cell.desc(),
            [this](std::string_view p_text)
            { return compileCondition(p_text, vocabulary()); },
            m_story_actions);
    }
}

// -----------------------------------------------------------------------------
void Simulation::sayAs(std::string_view p_actor, std::string p_text)
{
    if (!m_story || !m_story->isActor(p_actor))
    {
        throw std::invalid_argument("Simulation::sayAs: no actor '" +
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
void Simulation::addStoryAction(CustomStoryAction p_action)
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
void Simulation::resetWorld(Seed p_seed)
{
    m_faults.reset(p_seed.derive("faults"));
    m_cell.resources().restoreAll();
    m_cell.reset(p_seed);

    m_perception->reset(p_seed);
    if (m_story)
    {
        SimulatedStoryWorld world(*this);
        m_story->reset(world, p_seed);
    }
    m_talk->reset();
    if (m_logic != nullptr)
    {
        m_logic->reset(*this, p_seed);
    }
}

// -----------------------------------------------------------------------------
Result<void> Simulation::checkPictures() const
{
    std::vector<std::string> const unseen = m_cell.feed().findUnseen();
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
void Simulation::playStory(Seconds p_dt)
{
    // What the robots said joins what the actors say; then the actors play,
    // and the microphones hear the sentences of this step.
    m_talk->speak(m_story.get());
    if (m_story)
    {
        SimulatedStoryWorld world(*this);
        m_story->step(world, p_dt);
    }
    m_talk->playUser(m_story.get());
    m_talk->hear(m_story.get());
}

// -----------------------------------------------------------------------------
void Simulation::runLogic(Seconds p_dt, Seconds p_measured)
{
    if (m_logic == nullptr)
    {
        return;
    }
    // The robot side first, as on real robots; then the world and the truth,
    // which exist here only.
    m_mission.act(p_dt, p_measured);
    m_logic->simulate(m_cell, p_dt);
    m_logic->observe(std::as_const(*this), p_dt);
    m_mission.judge();
}

// -----------------------------------------------------------------------------
std::optional<double>
Simulation::requireQuery(std::string_view p_name,
                         std::vector<std::string> const& p_args) const
{
    for (std::vector<ConditionQuery> const* queries :
         { &m_mission.queries(), &m_simulation_queries })
    {
        if (findQuery(*queries, p_name) != nullptr)
        {
            return askQuery(*queries, p_name, p_args);
        }
    }
    return m_cell.requireQuery(p_name, p_args);
}

// -----------------------------------------------------------------------------
//! True while a gripper carries the entity @p p_id.
static bool isHeld(SimulatedCell const& p_cell, std::string_view p_id)
{
    compages::world::Entity const entity =
        const_cast<SimulatedCell&>(p_cell).entity(p_id);
    for (RobotRuntime const* robot : p_cell.runtimes())
    {
        for (VacuumGripper const& cup :
             robot->robot().actuators().each<VacuumGripper>())
        {
            if (entity && p_cell.held(cup) == entity.id())
            {
                return true;
            }
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
std::vector<ConditionQuery> Simulation::simulationQueries() const
{
    // Distance between where the robot believes an object is and where it
    // is. No answer when the object was never seen, its belief is older
    // than perception.max_age, or a gripper carries it (nobody tracks it).
    std::vector<ConditionQuery> queries = storyQueries(
        m_scenario.story,
        m_cell.desc(),
        [this]() noexcept { return static_cast<Story const*>(m_story.get()); },
        [this](std::string_view p_id) { return m_cell.requirePose(p_id); });
    queries.push_back(makeQuery(
        "belief_error",
        1U,
        [this](QueryArgs const& p_args) -> std::optional<double>
        {
            // Throws for an unknown entity, as every query.
            Vector3 const truth = m_cell.requirePose(p_args[0]).position;
            WorldPerson const* person =
                m_mission.beliefs().findPerson(p_args[0]);
            WorldObject const* object = m_mission.beliefs().find(p_args[0]);
            if (person == nullptr && (object == nullptr || !observed(*object) ||
                                      isHeld(m_cell, p_args[0])))
            {
                return std::nullopt;
            }
            Seconds const seen =
                person != nullptr ? person->seen : object->seen;
            if (m_cell.time() - seen > m_mission.spec().perception.max_age)
            {
                return std::nullopt;
            }
            Vector3 const believed =
                person != nullptr ? person->position : object->position;
            return norm(robotik::beliefFrame(m_mission) * believed - truth);
        }));
    return queries;
}

// -----------------------------------------------------------------------------
Trajectory Simulation::requireTrajectory(std::string_view p_name,
                                         std::string_view p_robot) const
{
    auto const found = m_mission.spec().trajectories.find(p_name);
    if (found == m_mission.spec().trajectories.end())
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
    if (path->frame == robot.id())
    {
        return result;
    }
    Pose const frame = path->frame.empty()
                           ? Pose{ Vector3::ZERO, Quaternion{} }
                           : m_cell.requireDescribedPose(path->frame);
    Pose const to_base = robot.base().pose.inverse() * frame;
    for (CartesianWaypoint& waypoint : result.waypoints)
    {
        waypoint.pose = to_base * waypoint.pose;
    }
    result.frame = robot.id();
    return result;
}

// -----------------------------------------------------------------------------
void Simulation::measure(Metrics& p_metrics) const
{
    Metrics& metrics = p_metrics;
    m_mission.measure(metrics);
    if (m_logic != nullptr)
    {
        m_logic->measure(*this, metrics);
    }
    if (ExternalWorld const* external = m_cell.external())
    {
        for (std::string const& name :
             m_cell.desc().physics.external_metrics)
        {
            metrics.set(name, external->value(name));
        }
    }
}

// -----------------------------------------------------------------------------
ConditionVocabulary Simulation::vocabulary() const
{
    ConditionVocabulary vocabulary;
    Metrics const table = metrics();
    vocabulary.metrics.assign(table.names().begin(), table.names().end());
    // The queries the other simulator answers come first: the compiler takes
    // the first query of a name.
    if (ExternalWorld const* external = m_cell.external())
    {
        for (std::string const& name :
             m_cell.desc().physics.external_queries)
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
                        external->value(term + ")"));
                } });
        }
    }
    std::vector<ConditionQuery> const& cell = m_cell.queries();
    vocabulary.queries.insert(
        vocabulary.queries.end(), cell.begin(), cell.end());
    std::vector<ConditionQuery> const& mission = m_mission.queries();
    vocabulary.queries.insert(
        vocabulary.queries.end(), mission.begin(), mission.end());
    vocabulary.queries.insert(vocabulary.queries.end(),
                              m_simulation_queries.begin(),
                              m_simulation_queries.end());
    return vocabulary;
}

} // namespace robotik
