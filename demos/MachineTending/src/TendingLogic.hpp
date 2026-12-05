// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TendingLogic.hpp
//! A robot cell with two machines and one arm: the cell of the course
//! "Graphes d'evenements et algebre (max,+)". The arm takes a part from the
//! stock, loads M1 (machining), moves the part to M2 (control), then puts it
//! out. A GRAFCET gives the order of the work; the chronometer of robotik-run
//! (--flowshop) gives the cycle time and the critical circuit.
//!
//! @par Contract
//! - Promises: the skills last exactly their durations, so a run gives the
//!   numbers of the course: 23 s with one part at a time (S1), 15 s when the
//!   arm reloads M1 first (S2).
//! - Expects: the scenario parameters u1, u2 (machining and control, s),
//!   move (empty move, s) and handle (a move with a part, s).
// ****************************************************************************

#pragma once

#include "RobotIK/Mission/ScenarioLogic.hpp"

#include <vector>

// ****************************************************************************
//! Adds the skills and the machine resources, and counts the parts.
// ****************************************************************************
class TendingLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::Mission& p_mission, robotik::SceneView* p_view) override;
    void reset(robotik::Mission& p_mission, robotik::Seed p_seed) override;
    void observe(robotik::Mission const& p_mission, robotik::Seconds p_dt) override;
    void measure(robotik::Mission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    //! Ends of the runs of Unload: one part out each.
    std::vector<double> m_outputs;
    //! Runs of the scheduler trace already read.
    std::size_t m_read = 0U;
};

// ****************************************************************************
//! A flow shop of two machines and three parts (jobs): each part goes
//! through M1, then M2. The GRAFCET gives the order of the parts; the
//! metric tending.makespan is the time when the last part leaves M2.
//! Johnson's rule gives the order with the shortest makespan.
// ****************************************************************************
class JobsLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::Mission& p_mission, robotik::SceneView* p_view) override;
    void measure(robotik::Mission const& p_mission,
                 robotik::Metrics& p_metrics) const override;
};
