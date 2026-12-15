// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Mission/ScenarioLogic.hpp"

class ColorDetector;

// Pick-and-place task skills (Detect / Approach / Reach / Grasp / Release)
// and, when a camera is rendered, the color detector of the application.
class PickPlaceLogic final: public robotik::ScenarioLogic
{
public:

    // @p_skills false keeps only the detector (RL overlay). @p_planner links
    // the PDDL domain to the skills (scenarios with a planner controller).
    explicit PickPlaceLogic(bool p_skills = true, bool p_planner = false)
        : m_skills(p_skills), m_planner(p_planner)
    {
    }

    void setup(robotik::Mission& p_mission,
               robotik::SceneView* p_view) override;

    [[nodiscard]] ColorDetector* detector() const
    {
        return m_detector;
    }

private:

    // The tools a person may ask for in words (a scenario with dialog:).
    void bindTools(robotik::DialogTools& p_tools);

    bool m_skills = true;
    bool m_planner = false;
    ColorDetector* m_detector = nullptr;
};
