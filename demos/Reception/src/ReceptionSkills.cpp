// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ReceptionSkills.hpp"

#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace reception
{

//! A person not seen for longer is gone for the attention.
static constexpr double FORGET_AFTER_S = 1.0;
//! A person comes when faster than this toward the robot (m/s)...
static constexpr double APPROACH_SPEED = 0.25;
//! ... and nearer than this (m).
static constexpr double APPROACH_RANGE = 5.0;

// -----------------------------------------------------------------------------
// ============================================================================
LookAtSkill::LookAtSkill(Attention const& p_attention, Settings p_settings)
    : m_attention(p_attention), m_settings(std::move(p_settings))
{
}

// -----------------------------------------------------------------------------
void LookAtSkill::reset()
{
    m_bound = false;
}

// -----------------------------------------------------------------------------
void LookAtSkill::drive(robotik::RobotContext& p_context,
                        robotik::Revolute p_joint,
                        double p_goal,
                        double p_dt)
{
    robotik::JointSet& joints = p_context.robot.getJoints();
    robotik::RevoluteLimits const limits = joints.getLimits(p_joint);
    double const goal =
        std::clamp(p_goal, limits.lower.value(), limits.upper.value());
    double const now = joints.getPosition(p_joint).value();
    double const error = goal - now;
    if (std::abs(error) < m_settings.dead_band.value())
    {
        joints.moveTo(p_joint, robotik::Radians(now));
        return;
    }
    double const step = std::clamp(error,
                                   -m_settings.speed.value() * p_dt,
                                   m_settings.speed.value() * p_dt);
    joints.moveTo(p_joint, robotik::Radians(now + step));
}

// -----------------------------------------------------------------------------
robotik::Status LookAtSkill::tick(robotik::RobotContext& p_context,
                                  robotik::Seconds p_dt)
{
    robotik::Robot& robot = p_context.robot;
    if (!m_bound)
    {
        m_yaw = robot.getJoints().requireRevolute(m_settings.yaw_joint);
        m_pitch = robot.getJoints().requireRevolute(m_settings.pitch_joint);
        m_bound = true;
    }
    double const dt = std::max(p_dt.value(), 1e-3);

    // Where to look: the person, the last place seen, or the front.
    robotik::WorldPerson const* person =
        p_context.beliefs.findPerson(m_attention.person);
    bool const fresh =
        person != nullptr &&
        (p_context.time - person->seen).value() <= FORGET_AFTER_S;
    bool const searching = !fresh && m_attention.seen.value() >= 0.0 &&
                           (p_context.time - m_attention.seen).value() <=
                               m_settings.search_time.value();
    if (!fresh && !searching)
    {
        drive(p_context, m_yaw, 0.0, dt);
        drive(p_context, m_pitch, 0.0, dt);
        return robotik::Status::RUNNING;
    }
    robotik::Vector3 target = fresh ? person->position : m_attention.last_seen;
    // The face is at a known height above the floor: lift the point in the
    // world frame (the estimated base), then come back to the base frame.
    robotik::Pose const base = robot.getBase().pose;
    robotik::Vector3 world = base * target;
    world.z = m_settings.face_height.value();
    target = base.inverse() * world;

    robotik::Vector3 const in_yaw =
        robot.requireFramePose(m_settings.yaw_link).inverse() * target;
    robotik::Vector3 const in_pitch =
        robot.requireFramePose(m_settings.pitch_link).inverse() * target;
    robotik::JointSet const& joints = robot.getJoints();
    double const yaw =
        joints.getPosition(m_yaw).value() + std::atan2(in_yaw.y, in_yaw.x);
    double const pitch =
        joints.getPosition(m_pitch).value() +
        std::atan2(-in_pitch.z, std::hypot(in_pitch.x, in_pitch.y));
    drive(p_context, m_yaw, yaw, dt);
    drive(p_context, m_pitch, pitch, dt);
    return robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void LookAtSkill::cancel(robotik::RobotContext& p_context)
{
    if (m_bound)
    {
        p_context.robot.getJoints().hold(m_yaw.id);
        p_context.robot.getJoints().hold(m_pitch.id);
    }
}

// -----------------------------------------------------------------------------
// ============================================================================
SaySkill::SaySkill(robotik::Speaker* p_voice,
                   Attention const& p_attention,
                   std::string p_id,
                   std::string p_text)
    : m_voice(p_voice), m_attention(p_attention), m_id(std::move(p_id)), m_text(std::move(p_text))
{
}

// -----------------------------------------------------------------------------
void SaySkill::reset()
{
    m_started = false;
}

// -----------------------------------------------------------------------------
robotik::Status SaySkill::tick(robotik::RobotContext& p_context,
                               robotik::Seconds /*p_dt*/)
{
    if (m_voice == nullptr)
    {
        return fail("no_speaker", "the robot has no speaker");
    }
    if (!m_started)
    {
        m_voice->say(m_id, m_text, m_attention.person, p_context.time);
        m_started = true;
        return robotik::Status::RUNNING;
    }
    return m_voice->isSpeaking(p_context.time) ? robotik::Status::RUNNING
                                             : robotik::Status::SUCCESS;
}

// -----------------------------------------------------------------------------
void SaySkill::cancel(robotik::RobotContext& p_context)
{
    // The words stop at once.
    if (m_voice != nullptr)
    {
        m_voice->disable(p_context.robot);
    }
}

// -----------------------------------------------------------------------------
// ============================================================================
CheckInSkill::CheckInSkill(robotik::Speaker* p_voice,
                           robotik::Microphone const* p_ear,
                           Attention const& p_attention,
                           VisitorRegister& p_visitors,
                           Visit* p_visit,
                           std::deque<Said>* p_said)
    : m_voice(p_voice),
      m_ear(p_ear),
      m_attention(p_attention),
      m_visitors(p_visitors),
      m_visit(p_visit),
      m_said(p_said)
{
}

// -----------------------------------------------------------------------------
void CheckInSkill::reset()
{
    m_person.clear();
    m_asked.clear();
    m_asked_at = robotik::Seconds(0.0);
    m_done = false;
}

// -----------------------------------------------------------------------------
//! The latest reply wins. Borrow its text only until this tick ends.
std::string const* CheckInSkill::lastReply(robotik::RobotContext const& p_context,
                                          char const* p_slot) const
{
    if (m_ear == nullptr)
    {
        return nullptr;
    }
    auto const heard = m_ear->getHeard();
    for (auto it = heard.rbegin(); it != heard.rend(); ++it)
    {
        if (it->speaker != m_person || it->to != p_context.robot.getId())
        {
            continue;
        }
        auto const reply = it->tells.find(p_slot);
        if (reply != it->tells.end())
        {
            return &reply->second;
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
//! Ask once and hand over to reception staff if the visitor does not reply.
void CheckInSkill::ask(robotik::RobotContext& p_context,
                       char const* p_slot,
                       char const* p_text)
{
    if (m_asked != p_slot)
    {
        m_asked = p_slot;
        m_asked_at = p_context.time;
        robotik::Speaker::Sentence question;
        question.time = p_context.time;
        question.id = std::string("ask_") + p_slot;
        question.text = p_text;
        question.to = m_person;
        question.asks = { p_slot };
        m_voice->say(std::move(question));
        return;
    }

    // Repeated ticks must neither repeat the question nor restart the timer.
    if (p_context.time - m_asked_at >= ANSWER_WAIT)
    {
        p_context.beliefs.remember("registered_" + m_person, 0.0);
        m_voice->say("request_not_understood",
                     "I could not understand your appointment details. Please "
                     "ask the reception staff.",
                     m_person,
                     p_context.time);
        m_done = true;
    }
}

// -----------------------------------------------------------------------------
//! Use the transcript directly without rebuilding a slot map every tick.
robotik::Status CheckInSkill::checkAppointment(robotik::RobotContext& p_context)
{
    // Missing and explicitly empty answers differ. In particular a visitor
    // can leave the time empty and let the agenda supply it.
    auto const fill = [&](char const* p_slot, char const* p_question,
                          std::string& p_value)
    {
        if (auto const* reply = lastReply(p_context, p_slot))
        {
            p_value = *reply;
            return true;
        }
        ask(p_context, p_slot, p_question);
        return false;
    };

    // Short-circuit at the first gap so we ask only one question at a time.
    VisitorRegister::Request request;
    if (!fill("name", "May I have your name, please?", request.visitor) ||
        !fill("host", "Whom do you come to see?", request.host) ||
        !fill("time", "At what time is your meeting?", request.time))
    {
        return robotik::Status::RUNNING;
    }
    answer(p_context, *m_voice, request);
    m_done = true;
    return robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
robotik::Status CheckInSkill::tick(robotik::RobotContext& p_context,
                                   robotik::Seconds /*p_dt*/)
{
    if (m_voice == nullptr)
    {
        return fail("no_speaker", "the robot has no speaker");
    }
    if (m_voice->isSpeaking(p_context.time))
    {
        return robotik::Status::RUNNING;
    }
    if (m_done)
    {
        return robotik::Status::SUCCESS;
    }
    // The dialog filled the request in words: no question left.
    if (m_said != nullptr && !m_said->empty())
    {
        Said const said = std::move(m_said->front());
        m_said->pop_front();
        m_person = said.person;
        answer(p_context, *m_voice, said.request);
        // The tree runs CheckIn again for the next visitor who asked.
        p_context.beliefs.remember("tool_CheckIn", m_said->empty() ? 0.0 : 1.0);
        m_done = true;
        return robotik::Status::RUNNING;
    }
    if (m_person.empty())
    {
        m_person = m_attention.person;
    }

    return checkAppointment(p_context);
}

// -----------------------------------------------------------------------------
void CheckInSkill::answer(robotik::RobotContext& p_context,
                          robotik::Speaker& p_voice,
                          VisitorRegister::Request const& p_request)
{
    VisitorRegister::Reply const reply =
        m_visitors.checkIn(p_request, p_context.time, p_context.time_of_day);
    bool const known =
        reply.outcome == VisitorRegister::Outcome::Registered ||
        reply.outcome == VisitorRegister::Outcome::AlreadyRegistered;
    if (m_visit != nullptr)
    {
        *m_visit = {};
        if (known)
        {
            *m_visit = { m_person, reply.appointment.room };
        }
    }
    p_context.beliefs.remember("registered_" + m_person, known ? 1.0 : 0.0);
    p_context.beliefs.remember("answered_" + m_person, 1.0);
    robotik::Speaker::Sentence sentence;
    sentence.time = p_context.time;
    sentence.to = m_person;
    switch (reply.outcome)
    {
        case VisitorRegister::Outcome::Registered:
            sentence.id = "registered";
            sentence.text = "Thank you, " + reply.appointment.visitor +
                            ". Your arrival for " + reply.appointment.host +
                            " at " + reply.appointment.time +
                            " is registered. " +
                            (m_visit != nullptr ? "I will guide you to "
                                                : "Please go to ") +
                            reply.appointment.room + ".";
            if (reply.before > EARLY)
            {
                sentence.text += " You are early: " + reply.appointment.host +
                                 " expects you at " + reply.appointment.time +
                                 ".";
            }
            sentence.tells = { { "room", reply.appointment.room } };
            break;
        case VisitorRegister::Outcome::TooLate:
            sentence.id = "too_late";
            sentence.text = "Your meeting with " + reply.appointment.host +
                            " was at " + reply.appointment.time +
                            ". Please ask the reception staff.";
            break;
        case VisitorRegister::Outcome::AlreadyRegistered:
            sentence.id = "already_registered";
            sentence.text =
                "Your arrival is already registered. Your meeting is in " +
                reply.appointment.room + ".";
            sentence.tells = { { "room", reply.appointment.room } };
            break;
        case VisitorRegister::Outcome::NotFound:
            sentence.id = "no_appointment";
            sentence.text = "I cannot find this appointment. Please ask the "
                            "reception staff.";
            break;
        case VisitorRegister::Outcome::Ambiguous:
            sentence.id = "ambiguous_appointment";
            sentence.text = "Several appointments match. Please ask the "
                            "reception staff to confirm yours.";
            break;
    }
    p_voice.say(std::move(sentence));
}

// -----------------------------------------------------------------------------
void CheckInSkill::cancel(robotik::RobotContext& p_context)
{
    if (m_voice != nullptr)
    {
        m_voice->disable(p_context.robot);
    }
}

// -----------------------------------------------------------------------------
// ============================================================================
//! Chooses the person to attend to (see AttentionScore).
//! True when @p p_name said something to the robot that it did not answer.
static bool asked(robotik::Robot const& p_robot,
                  robotik::Beliefs const& p_beliefs,
                  std::string const& p_name)
{
    if (p_beliefs.recall("answered_" + p_name).value_or(0.0) > 0.0)
    {
        return false;
    }
    auto const* ear = p_robot.getSensors().findFirst<robotik::Microphone>();
    if (ear == nullptr)
    {
        return false;
    }
    return std::ranges::any_of(
        ear->getHeard(),
        [&](robotik::Microphone::Heard const& p_heard) noexcept
        { return p_heard.speaker == p_name && p_heard.to == p_robot.getId(); });
}

// -----------------------------------------------------------------------------
static bt::Status attend(robotik::Robot const& p_robot,
                         robotik::Beliefs const& p_beliefs,
                         robotik::Seconds p_now,
                         Attention& p_attention,
                         AttentionScore const& p_score,
                         bt::Blackboard* p_board)
{
    robotik::Vector3 const robot = robotik::Vector3::ZERO;
    std::string best;
    double best_score = -1.0;
    double current_score = -1.0;
    for (robotik::WorldPerson const& person : p_beliefs.persons())
    {
        if ((p_now - person.seen).value() > FORGET_AFTER_S)
        {
            continue;
        }
        double const distance = robotik::floorDistance(person, robot).value();
        bool const comes =
            robotik::approachSpeed(person, robot).value() >= APPROACH_SPEED &&
            distance <= APPROACH_RANGE;
        bool const greeted =
            p_beliefs.recall("greeted_" + person.name).value_or(0.0) > 0.0;
        double const score =
            (comes && !greeted ? p_score.approaching : 0.0) +
            (asked(p_robot, p_beliefs, person.name) ? p_score.asked : 0.0) +
            p_score.near / (1.0 + distance);
        if (person.name == p_attention.person)
        {
            current_score = score;
        }
        if (score > best_score)
        {
            best_score = score;
            best = person.name;
        }
    }
    if (best.empty())
    {
        // Nobody: the gaze keeps the last place for a while (LookAtSkill).
        if (p_board != nullptr)
        {
            p_board->remove("person");
        }
        return bt::Status::FAILURE;
    }
    if (current_score >= 0.0 && best_score < current_score + p_score.margin)
    {
        best = p_attention.person;
    }
    p_attention.person = best;
    if (robotik::WorldPerson const* person = p_beliefs.findPerson(best))
    {
        p_attention.last_seen = person->position;
        p_attention.seen = person->seen;
    }
    if (p_board != nullptr)
    {
        p_board->set("person", best);
    }
    return bt::Status::SUCCESS;
}

// ****************************************************************************
//! A final tree action that calls a function with the tree shared memory.
// ****************************************************************************
class BoardLeaf final: public bt::CallbackLeaf
{
public:

    using Function = std::function<bt::Status(bt::Blackboard*)>;

    // -----------------------------------------------------------------------------
    explicit BoardLeaf(Function p_function)
        : CallbackLeaf([]() noexcept { return bt::Status::FAILURE; }),
          m_function(std::move(p_function))
    {
    }

    // -----------------------------------------------------------------------------
    void fillConfig(bt::NodeConfig& p_config) const override
    {
        BoardLeaf* self = const_cast<BoardLeaf*>(this);
        p_config.callback = [self]()
        { return self->m_function(self->blackboard().get()); };
    }

private:

    Function m_function;
};

// -----------------------------------------------------------------------------
void registerNodes(bt::NodeFactory& p_factory,
                   std::vector<std::string> const& p_facts,
                   robotik::Robot const& p_robot,
                   robotik::Beliefs& p_beliefs,
                   std::function<robotik::Seconds()> p_time,
                   Attention& p_attention,
                   AttentionScore p_score)
{
    p_factory.registerNode(
        "Attend",
        [&p_robot, &p_beliefs, p_time, &p_attention, p_score]()
        {
            return std::make_unique<BoardLeaf>(
                [&p_robot, &p_beliefs, p_time, &p_attention, p_score](
                    bt::Blackboard* p_board)
                {
                    return attend(p_robot,
                                  p_beliefs,
                                  p_time(),
                                  p_attention,
                                  p_score,
                                  p_board);
                });
        });
    for (std::string const& fact : p_facts)
    {
        p_factory.registerNode(
            "Remember(" + fact + ")",
            [&p_beliefs, &p_attention, fact]()
            {
                return std::make_unique<BoardLeaf>(
                    [&p_beliefs, &p_attention, fact](bt::Blackboard*)
                    {
                        if (p_attention.person.empty())
                        {
                            return bt::Status::FAILURE;
                        }
                        p_beliefs.remember(fact + "_" + p_attention.person,
                                           1.0);
                        return bt::Status::SUCCESS;
                    });
            });
    }
}

} // namespace reception
