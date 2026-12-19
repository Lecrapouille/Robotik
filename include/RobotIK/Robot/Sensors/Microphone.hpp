// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Microphone.hpp
//! Gives the robot the words spoken near it, as text.
//!
//! The current microphone uses the exact words of story actors within hearing
//! range, together with each sentence id. This replaces a real speech
//! recognizer for repeatable tests. The report identifies this simulated
//! source. A tree can already use conditions such as "(heard person_2 hello)".
//! The speaker name comes from the nearest estimated person within one metre of
//! the voice. If none is close enough, use @c unknown. Do not expose the actual
//! actor id. With @c hearing: meaning in the scenario, a sentence also
//! gives the slots it tells and asks (@ref Heard::tells): a mock of the
//! understanding, written in the report too.
//!
//! @par Contract
//! - Promises: each sentence heard once, in the order said; never the
//!   sentences of the robot itself.
//! - Expects: written by the mission only (a skill sees the sensor read
//!   only, through @ref Robot::getSensors).
//! - Limits: no noise, no missed word, no overlap of voices.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"

#include <functional>
#include <map>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! What the microphone needs: how far it hears.
// ****************************************************************************
struct MicrophoneDesc
{
    //! A sentence said farther from the robot is not heard.
    Length range{ 5.0 };
};

// ****************************************************************************
//! A microphone that hears the sentences said within its range.
//!
//! Why: a reception robot answers what people say to it. When: give it to
//! a robot that talks with people (`type: microphone` in the world file).
//! How: the mission gives it the sentences of the story at each step
//! (@ref hear); a condition reads them with @c (heard speaker id), a skill
//! with @ref getHeard.
//!
//! @code
//! auto const* ear = robot.getSensors().findFirst<robotik::Microphone>();
//! for (robotik::Microphone::Heard const& sentence : ear->getHeard())
//!     if (sentence.id == "question")
//!         answer(sentence.speaker);
//! @endcode
// ****************************************************************************
class Microphone final: public Sensor
{
public:

    // ************************************************************************
    //! A sentence heard.
    // ************************************************************************
    struct Heard
    {
        //! When it started.
        Seconds time{ 0.0 };
        //! Who said it, as the robot knows the speaker: a person of the
        //! beliefs, or @c unknown.
        std::string speaker;
        //! Id of the sentence (the transcript is perfect: the id is known).
        std::string id;
        //! The words.
        std::string text;
        //! Whom it was said to, or empty.
        std::string to;
        //! What the sentence tells, a value per slot; empty when the
        //! hearing is @c text (the robot must understand the words).
        std::map<std::string, std::string, std::less<>> tells;
        //! The slots it asks for; empty when the hearing is @c text.
        std::vector<std::string> asks;
    };

    // -------------------------------------------------------------------------
    //! @param p_name Sensor name, also its resource name.
    //! @param p_config How far it hears.
    // -------------------------------------------------------------------------
    Microphone(std::string p_name, MicrophoneDesc p_config)
        : Sensor(std::move(p_name), Frequency(0.0)), m_config(p_config)
    {
    }

    // -------------------------------------------------------------------------
    //! Adds a sentence heard. The mission calls it at each step, a skill
    //! cannot (see the file comment).
    //! @param p_sentence The sentence.
    // -------------------------------------------------------------------------
    void hear(Heard p_sentence)
    {
        m_heard.push_back(std::move(p_sentence));
    }

    // -------------------------------------------------------------------------
    //! @param p_speaker Who said it.
    //! @param p_id Id of the sentence.
    //! @return True when the microphone heard this sentence of this speaker
    //!   since the reset: what @c (heard speaker id) reads.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasHeard(std::string_view p_speaker,
                                std::string_view p_id) const
    {
        for (Heard const& sentence : m_heard)
        {
            if (sentence.speaker == p_speaker && sentence.id == p_id)
            {
                return true;
            }
        }
        return false;
    }

    // -------------------------------------------------------------------------
    //! @return Every sentence heard since the reset, in the order said: a
    //!   skill reads the words and the speaker from it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<Heard const> getHeard() const
    {
        return m_heard;
    }

    // -------------------------------------------------------------------------
    //! @return The configuration given at construction (how far it hears).
    // -------------------------------------------------------------------------
    [[nodiscard]] MicrophoneDesc const& getConfig() const
    {
        return m_config;
    }

protected:

    //! Samples nothing from the robot: the mission writes what is heard.
    bool sample(RobotRuntime const& /*p_robot*/, Seconds /*p_now*/) noexcept override
    {
        return false;
    }

    //! A new run: nothing heard.
    void restart() override
    {
        m_heard.clear();
    }

private:

    //! How far it hears.
    MicrophoneDesc m_config;
    //! The sentences heard, in order.
    std::vector<Heard> m_heard;
};

} // namespace robotik
