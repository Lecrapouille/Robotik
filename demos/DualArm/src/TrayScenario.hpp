// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TrayScenario.hpp
//! One arm supports a tray of glasses. The other drills a path on the tray.
//! This file connects their skills to the timed planning actions.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <set>
#include <string>
#include <vector>

namespace robotik
{
class PlanningDomain;
class SkillScheduler;
} // namespace robotik

namespace dual_arm
{

// ****************************************************************************
//! Scenario hooks for the tray scenario. Publishes @c dual_arm.overlap
//! (seconds during which both arms ran a skill) and @c dual_arm.contact
//! (seconds during which a tool touched one of the entities it works on).
// ****************************************************************************
class TrayScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    static void addCarrierSkills(robotik::SkillScheduler& p_skills,
                                 robotik::Robot const& p_robot);
    static void addDrillSkills(robotik::SimulatedMission& p_mission,
                               robotik::Robot const& p_robot);
    void addPlanning(robotik::PlanningDomain& p_domain);

private:

    std::vector<std::string> m_trays;
    //! Trays the drill followed its path on (its skill succeeded).
    std::set<std::string, std::less<>> m_drilled;
    //! Arguments of (touching tool workpiece), for each tool and what it
    //! works on.
    std::vector<std::vector<std::string>> m_touches;
    double m_overlap = 0.0;
    double m_contact = 0.0;
};

} // namespace dual_arm
