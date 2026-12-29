// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TidyScenario.hpp
//! Joins the role of the tidy room to its robot: the skills, what the robot
//! reads of the room, what a person may tell it, and the child who plays.
//!
//! @par Contract
//! - Promises: no order between the toys is written here. The logic gives the
//!   distance to a toy (@ref robotik::PlanningDomain::estimate); the mission
//!   chooses.
//! - Expects: a robot @c base that carries a robot @c arm; props of the kinds
//!   @c toy and @c box.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

namespace tidy_room
{

// ****************************************************************************
//! The logic of every scenario of this plugin: the skills, and what the
//! robot sees. What a tidy toy is stands in the domain, not here.
// ****************************************************************************
class TidyScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;

private:

    void addSkills(robotik::SimulatedMission& p_mission);
    void addPlanning(robotik::PlanningDomain& p_domain);
};

} // namespace tidy_room
