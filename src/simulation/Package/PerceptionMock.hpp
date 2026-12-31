// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PerceptionMock.hpp
//! The beliefs that the simulator writes itself, from the truth, when a
//! scenario asks for no detector (perception: truth or noisy_truth).
//!
//! @par Contract
//! - Promises: an object of the level @c sensed is never written here; nothing
//!   is written when no sensor works, as for the detectors.
//! - Expects: the cell and the mission outlive it.
// ****************************************************************************

#pragma once

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <functional>
#include <map>
#include <string>

namespace robotik
{

//! @return The frame of the beliefs, from the true base: it turns the truth
//!   into beliefs (@ref beliefFrame gives the one the robot knows).
[[nodiscard]] Pose trueBeliefFrame(SimulatedCell const& p_cell,
                                   Mission const& p_mission);

// ****************************************************************************
//! Plays the detectors for the objects that a scenario does not ask to see.
//!
//! Why apart from @ref Simulation: it is a cheat, chosen by the scenario and
//! written in the report, that no real robot has.
// ****************************************************************************
class PerceptionMock
{
public:

    //! Reads the level of each object in the mission.
    PerceptionMock(SimulatedCell& p_cell, Mission& p_mission);

    //! @return True when an object or more must be seen by the detectors.
    [[nodiscard]] bool isAnySensed() const
    {
        return m_any_sensed;
    }

    //! Starts an episode: the robot knows the described place of each object,
    //! not where the seed put it.
    void reset(Seed p_seed);

    //! After a step: writes the objects of the levels @c truth and
    //! @c noisy_truth.
    //! @param p_story Tells which actors are there, or null.
    void update(Story const* p_story);

    //! Writes the true place of every object, whatever its level.
    void placeAll();

private:

    SimulatedCell& m_cell;
    Mission& m_mission;
    //! Where the beliefs about each object come from, by id.
    std::map<std::string, PerceptionFidelity, std::less<>> m_levels;
    //! An object or more has a level other than @c sensed.
    bool m_needed = false;
    bool m_any_sensed = true;
    //! Noise and misses of the level @c noisy_truth.
    Random m_random;
};

} // namespace robotik
