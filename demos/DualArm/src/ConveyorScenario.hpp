// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ConveyorScenario.hpp
//! Two arms and a conveyor: the skills of each robot, the observers
//! and bindings of the PDDL domain, and the belt.
// ****************************************************************************

#pragma once

#include "Conveyor.hpp"

#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"
#include "RobotIK/Robot/Robot.hpp"

namespace robotik
{
class PlanningDomain;
class SkillScheduler;
} // namespace robotik

namespace dual_arm
{

// ****************************************************************************
//! Scenario hooks for the conveyor scenarios. Publishes @c dual_arm.overlap:
//! simulated seconds during which both arms ran a skill.
// ****************************************************************************
class ConveyorScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void simulate(robotik::SimulatedCell& p_cell, robotik::Seconds p_dt) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

private:

    static void addArmSkills(robotik::SkillScheduler& p_skills,
                             robotik::Robot const& p_robot);
    static void addPlanning(robotik::PlanningDomain& p_domain);

private:

    Conveyor m_conveyor;
    //! Time with both arms at work (s).
    double m_overlap = 0.0;
};

} // namespace dual_arm
