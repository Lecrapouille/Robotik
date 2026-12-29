// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ReceptionSkills.hpp
//! What the reception robot knows how to do: look at a person, say a
//! sentence, check an appointment and remember whom it answered. The tree
//! of the scenario (scenarios/reception.bt.yaml) says when.
//!
//! @par Contract
//! Skills read beliefs and microphone transcripts. CheckIn records arrivals
//! in a plugin service. That service and Attention must outlive the skills.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include "Escort.hpp"
#include "VisitorRegister.hpp"

#include "RobotIK/Common/TreeTypes.hpp"

#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace reception
{

// ****************************************************************************
//! The person the robot attends to, shared by the node @c Attend that
//! chooses it and the skills that use it (the gaze, the words).
// ****************************************************************************
struct Attention
{
    //! Name of the person in the beliefs, or empty.
    std::string person;
    //! Last place the person was seen (frame of the beliefs).
    robotik::Vector3 last_seen = robotik::Vector3::ZERO;
    //! When the person was seen there.
    robotik::Seconds seen{ -1.0 };
};

// ****************************************************************************
//! Turns the head toward the face of the person attended to, and keeps it
//! there. Never ends by itself: a tree cancels it.
//!
//! Calculate each head angle from the target position relative to that joint:
//! - yaw += atan2(y, x);
//! - pitch += atan2(-z, |xy|), where positive pitch looks down.
//! Limit the speed and keep each angle within its joint limits. Ignore small
//! errors so the head does not shake. If the person disappears, look at the
//! last known position for @c search_time. Then look forwards.
// ****************************************************************************
class LookAtSkill final: public robotik::Skill
{
public:

    struct Settings
    {
        std::string yaw_joint = "head_yaw_joint";
        std::string pitch_joint = "head_pitch_joint";
        std::string yaw_link = "head_yaw_link";
        std::string pitch_link = "head_pitch_link";
        robotik::Length face_height{
            1.5
        }; //!< Eyes of a person above the floor (m).
        robotik::AngularVelocity speed{ 1.5 }; //!< rad/s.
        robotik::Radians dead_band{ 0.02 };    //!< rad.
        robotik::Seconds search_time{ 2.0 };   //!< s.
    };

    LookAtSkill(Attention const& p_attention, Settings p_settings);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    //! Moves one joint toward @p p_goal at the limited speed.
    void drive(robotik::RobotContext& p_context,
               robotik::Revolute p_joint,
               double p_goal,
               double p_dt);

    Attention const& m_attention;
    Settings m_settings;
    robotik::Revolute m_yaw{};
    robotik::Revolute m_pitch{};
    bool m_bound = false;
};

// ****************************************************************************
//! Says one sentence of the scenario to the person attended to, and ends
//! when its words end. Its node is named @c Say(id).
// ****************************************************************************
class SaySkill final: public robotik::Skill
{
public:

    SaySkill(robotik::Speaker* p_voice,
             Attention const& p_attention,
             std::string p_id,
             std::string p_text);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Speaker* m_voice;
    Attention const& m_attention;
    std::string m_id;
    std::string m_text;
    bool m_started = false;
};

// ****************************************************************************
//! Registers the arrival of the person attended to, as a dialogue.
//!
//! The skill reads what the person told in the sentences the microphone
//! heard: the slots @c name, @c host and @c time (a scenario with
//! @c hearing: meaning gives them with the words; with @c text the robot
//! gets none, and a parser or an LLM must find them, see ROADMAP-HRI.md).
//! While a slot is missing, the robot asks for it (@c ask_name, with
//! @c asks: name) and waits for the answer. With the three slots, it checks
//! the agenda and the hour (@c RobotContext::time_of_day), and says the
//! result (@c registered, @c no_appointment, @c too_late...). A
//! question without an answer after @ref ANSWER_WAIT ends with
//! @c request_not_understood. The declared visitor comes from the words,
//! independently of the track name in Attention. The voice resource must be
//! reserved by the scheduler.
//!
//! @code
//! skills.add<reception::CheckInSkill>(check_in, voice, ear, attention, visitors);
//! @endcode
// ****************************************************************************
class CheckInSkill final: public robotik::Skill
{
public:

    //! How long the robot waits for the answer to a question.
    static constexpr robotik::Seconds ANSWER_WAIT{ 10.0 };
    //! A visitor sooner than this before the meeting hears that the host
    //! expects them later.
    static constexpr robotik::Seconds EARLY{ 300.0 };

    //! A request that the dialog filled.
    struct Said
    {
        //! Who asked. When the robot answers, it may look at another person.
        std::string person;
        //! The details of the meeting.
        VisitorRegister::Request request;
    };

    //! @param p_said Requests filled by the dialog (tool check_in), the
    //!   oldest first, used in place of the tells of the microphone; null:
    //!   the tells.
    CheckInSkill(robotik::Speaker* p_voice,
                 robotik::Microphone const* p_ear,
                 Attention const& p_attention,
                 VisitorRegister& p_visitors,
                 Visit* p_visit = nullptr,
                 std::deque<Said>* p_said = nullptr);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Status checkAppointment(robotik::RobotContext& p_context);
    std::string const* lastReply(robotik::RobotContext const& p_context,
                                 char const* p_slot) const;
    void ask(robotik::RobotContext& p_context, char const* p_slot, char const* p_text);

    //! Checks the agenda with the three slots and says the result.
    void answer(robotik::RobotContext& p_context,
                robotik::Speaker& p_voice,
                VisitorRegister::Request const& p_request);

    robotik::Speaker* m_voice;
    robotik::Microphone const* m_ear;
    Attention const& m_attention;
    VisitorRegister& m_visitors;
    Visit* m_visit;
    //! The requests of the dialog, each taken once; null without dialog.
    std::deque<Said>* m_said;
    //! Whom this run answers, chosen at its start: who asked, else the
    //! person attended to. It stays when the attention moves.
    std::string m_person;
    //! The slot asked last, or empty.
    std::string m_asked;
    //! When it was asked.
    robotik::Seconds m_asked_at{ 0.0 };
    //! The result is said: the skill ends with its words.
    bool m_done = false;
};

// ****************************************************************************
//! How the node @c Attend scores a person: the robot attends to the one
//! with the best score; it changes only for a score better by @c margin.
// ****************************************************************************
struct AttentionScore
{
    double approaching = 2.0; //!< A person who comes and is not greeted.
    double asked = 3.0;       //!< A person heard and not answered.
    double near = 1.0;        //!< Times 1 / (1 + distance).
    double margin = 0.5;      //!< Hysteresis.
};

// ----------------------------------------------------------------------------
//! Register the reception decisions that do not move a device:
//! - @c Attend chooses a person using @ref AttentionScore. It writes @c person
//! to the tree memory and @p p_attention. It fails when nobody is visible.
//! - @c Remember(k) saves @c k_<person> = 1 for each fact in @p p_facts. The
//! tree can read it with @c (memory k_${person}).
//! @param p_factory The factory of the mission.
//! @param p_facts The facts the tree may remember.
//! @param p_robot The robot, for its microphone (what it heard).
//! @param p_beliefs The beliefs of the robot.
//! @param p_time The clock of the robot.
//! @param p_attention The person attended to; outlives the trees.
//! @param p_score How a person is scored.
// ----------------------------------------------------------------------------
void registerNodes(bt::NodeFactory& p_factory,
                   std::vector<std::string> const& p_facts,
                   robotik::Robot const& p_robot,
                   robotik::Beliefs& p_beliefs,
                   std::function<robotik::Seconds()> p_time,
                   Attention& p_attention,
                   AttentionScore p_score = {});

} // namespace reception
