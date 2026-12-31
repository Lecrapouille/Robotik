// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StoryTalk.hpp
//! The voices of a simulation: what the people of the story and the robots say
//! to each other. A perfect speech recognition stands between them
//! (Microphone.hpp).
//!
//! @par Contract
//! - Promises: each sentence is heard once, in order, when its actor ends it.
//! - Expects: the cell and the mission outlive it.
// ****************************************************************************

#pragma once

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

namespace robotik
{

// ****************************************************************************
//! Carries the sentences between the story and the robots. At each step:
//! @ref speak, then the actors play, then @ref playUser and @ref hear.
// ****************************************************************************
class StoryTalk
{
public:

    StoryTalk(SimulatedCell& p_cell, Mission& p_mission)
        : m_cell(p_cell), m_mission(p_mission)
    {
    }

    //! Starts an episode: nothing is heard yet.
    void reset()
    {
        m_heard = 0U;
        m_user_said = 0U;
    }

    //! Puts the sentences of the robot speakers in the story (or drops them
    //! without a story).
    void speak(Story* p_story);
    //! Says the next sentence of @c dialog.user when its turn comes.
    void playUser(Story* p_story);
    //! Gives the microphones the sentences said in their range.
    void hear(Story* p_story);

    //! @return True once every sentence of @c dialog.user is said, and the
    //!   robot has nothing left to do for it.
    [[nodiscard]] bool isDone() const;

private:

    //! Gives a sentence of @c dialog.user to the robot that talks.
    void hearUser(Utterance const& p_sentence);

    SimulatedCell& m_cell;
    Mission& m_mission;
    //! Sentences of the story already given to the microphones.
    std::size_t m_heard = 0U;
    //! Sentences of @c dialog.user already said.
    std::size_t m_user_said = 0U;
};

} // namespace robotik
