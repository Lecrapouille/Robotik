// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TendingSkills.hpp
//! The skills of the machine tending cell. The arm moves its suction cup
//! over the stations (GotoSkill) or carries a part from one station to the
//! next (CarrySkill); a machine works on its part with its door closed
//! (MachineSkill).
//!
//! @par Contract
//! - Promises: each skill lasts exactly its duration, whatever the arm
//!   does: the chronometer of robotik-run measures the cell on these
//!   durations. The arm follows the path; it is not waited for.
//! - Expects: one arm with a vacuum cup; the stations and the parts in the
//!   beliefs (scenario `perception: { fidelity: truth }`).
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/CellSkill.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Math.hpp"

#include "RobotIK/Robot/Actuators.hpp"

#include <string>
#include <vector>

namespace tending
{

// ****************************************************************************
//! A machine of the cell, as the world sees it: its door is closed while it
//! works. The machine skill says when it works; the scenario logic moves
//! the door (TendingScenario::simulate).
// ****************************************************************************
struct Machine
{
    //! Id of the door entity.
    std::string door;
    //! Door position when the machine waits (in its body) and when it
    //! works (over the chamber), world frame.
    robotik::Vector3 open;
    robotik::Vector3 closed;
    //! True while the machine skill runs.
    bool working = false;
};

// ****************************************************************************
//! Moves the cup above a station (a belief, as stock or m1), in an exact
//! time: an empty move of the arm.
// ****************************************************************************
class GotoSkill final: public robotik::Skill
{
public:

    GotoSkill(std::string p_station, robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    std::string m_station;
    robotik::Seconds m_duration;
    robotik::Vector3 m_from;
    robotik::Vector3 m_to;
    robotik::Seconds m_elapsed{};
    robotik::Quaternion m_down{};
    bool m_started = false;
};

// ****************************************************************************
//! Takes the part that lies in one station and puts it in another one, in
//! an exact time: down to the part, suction, up, across, down, release,
//! up. Without a part in the station the arm does the same moves empty.
// ****************************************************************************
class CarrySkill final: public robotik::Skill
{
public:

    //! @param p_parts Ids of the parts of the cell, in the beliefs.
    CarrySkill(robotik::VacuumGripper* p_cup,
               std::string p_from,
               std::string p_to,
               std::vector<std::string> p_parts,
               robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Status beginTransfer(robotik::RobotContext& p_context);
    robotik::Vector3 targetAt(double p_s);

    robotik::VacuumGripper* m_cup;
    std::string m_from;
    std::string m_to;
    std::vector<std::string> m_parts;
    robotik::Seconds m_duration;
    //! The part taken, or empty.
    std::string m_part;
    //! Where the cup starts, takes the part, and leaves it (base frame).
    robotik::Vector3 m_start;
    robotik::Vector3 m_take;
    robotik::Vector3 m_put;
    robotik::Seconds m_elapsed{};
    robotik::Quaternion m_down{};
    bool m_started = false;
};

// ****************************************************************************
//! A machine working on its part for a fixed time, its door closed.
// ****************************************************************************
class MachineSkill final: public robotik::CellSkill
{
public:

    MachineSkill(Machine& p_machine, robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::CellContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::CellContext& p_context) override;

private:

    Machine& m_machine;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

} // namespace tending
