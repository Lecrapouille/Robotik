// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TidyLogic.hpp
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
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <string>
#include <vector>

namespace tidy_room
{

// ****************************************************************************
//! The logic of @c tidy_room.scenario.yaml.
// ****************************************************************************
class TidyLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    //! The child takes a toy out of its box, once (parameter @c mess).
    void simulate(robotik::RoboticCell& p_cell, robotik::Seconds p_dt) override;

private:

    void addSkills(robotik::SimulatedMission& p_mission);
    void addPlanning(robotik::PlanningDomain& p_domain);

    std::vector<std::string> m_boxes;
    //! What the child does: when, which toy, where it lands.
    struct Mess
    {
        robotik::Seconds at{};
        std::string toy;
        double x = 0.0;
        double y = 0.0;
        bool done = true;
    } m_mess;
};

} // namespace tidy_room
