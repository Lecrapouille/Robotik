// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Say.hpp
//! A skill that speaks (lesson 27). Lesson 12 explains how to write a skill.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Actuators.hpp"

#include <string>
#include <utility>

// ****************************************************************************
//! Says a sentence, and ends with its last word.
// ****************************************************************************
class Say final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_voice Loudspeaker. It must live longer than the skill.
    //! @param p_text The words.
    Say(robotik::Speaker& p_voice, std::string p_text)
        : m_voice(p_voice), m_text(std::move(p_text))
    {
    }

    // -----------------------------------------------------------------------------
    //! Before each run.
    void reset() override
    {
        m_started = false;
    }

    // -----------------------------------------------------------------------------
    //! One step: start to speak, then wait for the end.
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds) override
    {
        if (!m_started)
        {
            m_started = true;
            m_voice.say("sentence", m_text, "", p_context.time);
        }
        return m_voice.isSpeaking(p_context.time) ? robotik::Status::RUNNING
                                                  : robotik::Status::SUCCESS;
    }

    // -----------------------------------------------------------------------------
    //! The words stop at once.
    void cancel(robotik::RobotContext& p_context) override
    {
        m_voice.disable(p_context.robot);
    }

private:

    robotik::Speaker& m_voice;
    std::string m_text;
    bool m_started = false; //!< True after the first step of a run.
};
