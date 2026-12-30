// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StoryTalk.hpp"

#include "PerceptionMock.hpp"

#include "RobotIK/Mission/Agenda.hpp"
#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

//! Height of the words of a robot above its base (m).
static constexpr double ROBOT_SPEECH_HEIGHT_M = 1.0;
//! A voice is the person of the beliefs within this distance (m).
static constexpr double SPEAKER_MATCH_M = 1.0;

namespace robotik
{

// -----------------------------------------------------------------------------
void StoryTalk::speak(Story* p_story)
{
    for (std::unique_ptr<RobotRuntime> const& runtime : m_cell.runtimes())
    {
        for (Speaker& voice : runtime->robot().actuators().each<Speaker>())
        {
            for (Speaker::Sentence& sentence : voice.takeSaid())
            {
                if (compages::world::Entity robot =
                        m_cell.entity(runtime->robot().id()))
                {
                    robot.set(ecs::Speech{ sentence.text,
                                           Length(ROBOT_SPEECH_HEIGHT_M) });
                }
                if (p_story != nullptr)
                {
                    p_story->addUtterance(
                        Utterance{ sentence.time,
                                   runtime->robot().id(),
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
void StoryTalk::hear(Story* p_story)
{
    if (p_story == nullptr)
    {
        return;
    }
    // A perfect transcript of the sentences said within range (a mock of
    // speech recognition, see Microphone.hpp), with their meaning when the
    // scenario asks for it (hearing: meaning). A recognizer gives the words
    // of a person when the sentence ends: the sentences wait, in order,
    // while their actor still speaks.
    std::vector<Utterance> const& said = p_story->utterances();
    for (; m_heard < said.size(); ++m_heard)
    {
        Utterance const& sentence = said[m_heard];
        if (sentence.speaker == USER_SPEAKER)
        {
            hearUser(sentence);
            continue;
        }
        if (p_story->isActor(sentence.speaker) &&
            p_story->requireActor(sentence.speaker).speaking)
        {
            break;
        }
        Vector3 const from = m_cell.requirePose(sentence.speaker).position;
        // Who speaks, for the robot: the person of its beliefs nearest to
        // the voice (a mock of the direction of the sound), else unknown.
        Vector3 const voice =
            trueBeliefFrame(m_cell, m_mission).inverse() * from;
        std::string speaker = "unknown";
        double nearest = SPEAKER_MATCH_M;
        for (WorldPerson const& person : m_mission.beliefs().persons())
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
            if (runtime->robot().id() == sentence.speaker)
            {
                continue;
            }
            Vector3 const at = runtime->trueBase().pose.position;
            double const distance = std::hypot(from.x - at.x, from.y - at.y);
            SensorSet& sensors = runtime->sensors();
            for (Microphone& ear : sensors.each<Microphone>())
            {
                if (sensors.isAvailable(ear) &&
                    distance <= ear.config().range.value())
                {
                    Microphone::Heard heard{
                        sentence.time, speaker, sentence.id, sentence.text,
                        sentence.to,   {},      {}
                    };
                    if (m_mission.spec().hearing == HearingFidelity::Meaning)
                    {
                        heard.tells = sentence.tells;
                        heard.asks = sentence.asks;
                    }
                    ear.hear(std::move(heard));
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
void StoryTalk::hearUser(Utterance const& p_sentence)
{
    // The person of dialog.user has no body: the microphones of the robot
    // that talks hear every word, at any distance.
    RobotRuntime& runtime =
        m_cell.requireRuntime(m_mission.findDialog()->robot());
    SensorSet& sensors = runtime.sensors();
    for (Microphone& ear : sensors.each<Microphone>())
    {
        if (sensors.isAvailable(ear))
        {
            ear.hear(Microphone::Heard{ p_sentence.time,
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
void StoryTalk::playUser(Story* p_story)
{
    if (m_mission.findDialog() == nullptr || p_story == nullptr)
    {
        return;
    }
    std::vector<std::string> const& lines = m_mission.findDialog()->spec().user;
    if (m_user_said >= lines.size())
    {
        return;
    }
    // The first sentence at the start; each next one when the robot asked
    // a question, or when it has nothing left to do for the last one.
    if (m_user_said > 0U && !m_mission.findDialog()->isWaitingForAnswer() &&
        !m_mission.findDialog()->isIdle(m_mission))
    {
        return;
    }
    p_story->addUtterance(Utterance{ m_cell.time(),
                                     std::string(USER_SPEAKER),
                                     "user_" + std::to_string(m_user_said + 1U),
                                     lines[m_user_said],
                                     m_mission.findDialog()->robot(),
                                     {},
                                     {} });
    ++m_user_said;
}

// -----------------------------------------------------------------------------
bool StoryTalk::isDone() const
{
    if (m_mission.findDialog() == nullptr ||
        m_mission.findDialog()->spec().user.empty() ||
        m_user_said < m_mission.findDialog()->spec().user.size())
    {
        return false;
    }
    // The robot also goes back to its place.
    if (Agenda const* agenda = m_mission.diagnostics().agenda;
        agenda != nullptr && !agenda->isDone() &&
        !m_mission.findDialog()->isWaitingForAnswer())
    {
        return false;
    }
    // The last words are heard, and written in the story, at the next step.
    if (std::ranges::any_of(m_cell.robots(),
                            [](Robot const* p_robot)
                            {
                                auto const* voice =
                                    p_robot->actuators().findFirst<Speaker>();
                                return voice != nullptr && voice->hasSaid();
                            }))
    {
        return false;
    }
    // A question nobody will answer ends the run as well.
    return m_mission.findDialog()->isIdle(m_mission) ||
           m_mission.findDialog()->isWaitingForAnswer();
}

} // namespace robotik
