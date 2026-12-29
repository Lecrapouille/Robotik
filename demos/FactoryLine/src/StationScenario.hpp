// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file StationScenario.hpp
//! One station of a factory line: an arm takes a part, works on it, puts it
//! out. It follows the protocol of robotik::Factory: it reads in its
//! beliefs how many parts wait for it and how much room is left after it,
//! and it publishes how many parts it took and put out.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"
#include "RobotIK/Robot/Joints.hpp"

// ****************************************************************************
//! A station of the line (scenario parameters @c work and @c swing).
//!
//! The work on a part is a move of the base of the arm: from the side where
//! the parts arrive to the side where they leave, in @c work seconds. The
//! station takes a part when @c (memory parts_waiting) is one or more, and
//! puts it out when @c (memory output_room) is one or more; it waits with
//! the part otherwise (the belt after it is full). Without a factory these
//! facts are never written: the station works without end, to be watched
//! alone in the simulator.
// ****************************************************************************
class StationScenario final: public robotik::ScenarioHooks
{
public:

    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    void advancePart(robotik::RobotContext& p_context);

    //! What the station does now.
    enum class Phase
    {
        Idle,    //!< No part: the arm waits on the input side.
        Working, //!< A part: the arm moves it to the output side.
        Blocked, //!< The work is done, no room after the station.
    };

    //! Base joint of the arm, found once.
    robotik::Revolute m_base;
    //! Time on one part.
    robotik::Seconds m_work{ 2.0 };
    //! How far the base turns to each side of its home.
    robotik::Radians m_swing{ 0.8 };
    //! What the station does now.
    Phase m_phase = Phase::Idle;
    //! When the work on the current part started.
    robotik::Seconds m_since{};
    //! Parts taken since the reset.
    double m_parts_in = 0.0;
    //! Parts put out since the reset.
    double m_parts_out = 0.0;
};
