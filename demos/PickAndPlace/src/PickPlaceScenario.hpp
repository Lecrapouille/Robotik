// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

class ColorDetector;

// ****************************************************************************
//! The skills of a pick and place (Detect, Approach, Reach, Transit, Grasp,
//! Release), the colour detector that names the objects in the pictures, and
//! what the robot sees for a planner, a GRAFCET or a question.
// ****************************************************************************
class PickPlaceScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;

    //! @return The detector, or null in a world without objects.
    [[nodiscard]] ColorDetector* detector() const
    {
        return m_detector;
    }

private:

    ColorDetector* m_detector = nullptr;
};
