// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "PainterScene.hpp"

#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include <map>
#include <string>
#include <vector>

namespace robotik
{
class PlanningDomain;
} // namespace robotik

// ****************************************************************************
//! The dip, mark and rinse gestures, and the ink left on the rendered canvas.
//! The easel and the canvas belong to the world, not to the scenario logic.
// ****************************************************************************
class PainterScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    //! The brush leaves ink where it touches the canvas: what the world does,
    //! in simulation only.
    void simulate(robotik::SimulatedCell& p_cell, robotik::Seconds p_dt) override;
    //! painter.stroke_deviation: largest distance (m), in the plane of
    //! the canvas, between the brush while it inks and the straight line of
    //! its stroke. painter.inked: number of steps that laid ink.
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    //! Links the PDDL domain (painter.domain.pddl) to the gestures.
    void registerPlanning(robotik::PlanningDomain& p_domain);

private:

    painter::Stroke m_stroke;
    //! Waypoints of each stroke, in the world frame.
    std::map<std::string, std::vector<robotik::Pose>, std::less<>> m_paths;
    double m_deviation = 0.0;
    int m_inked = 0;
};
