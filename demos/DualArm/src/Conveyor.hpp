// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Conveyor.hpp
//! The conveyor of the cell: the skill commands it, the scenario logic moves
//! the part it carries (abstract physics: the part rides at the belt speed).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Autonomy/Skills/CellSkill.hpp"

#include <string>
#include <vector>

namespace robotik
{
class SimulatedCell;
}

namespace dual_arm
{

// ****************************************************************************
//! The belt: carries one part at a time along a path of the world
//! (off the infeed table, across to a lane, down the lane).
// ****************************************************************************
class Conveyor
{
public:

    //! Resource of the belt: the skill holds it alone, a fault stops it.
    static constexpr char const* RESOURCE = "conveyor";

    //! Starts carrying @p_part through @p_path (world frame, x and y).
    void carry(std::string p_part, std::vector<robotik::Vector3> p_path);

    //! Stops the belt where it is.
    void stop();

    //! Forgets the last delivery (new episode); the belt is no longer jammed.
    void reset();

    //! Jams the belt (true): the part stays where it is until it is freed
    //! (false). The story of a scenario does it with the action @c jam.
    void jam(bool p_jammed)
    {
        m_jammed = p_jammed;
    }

    //! @return True while the belt is jammed.
    [[nodiscard]] bool isJammed() const
    {
        return m_jammed;
    }

    //! Part brought to its goal by the last @ref carry, or empty.
    [[nodiscard]] std::string const& delivered() const
    {
        return m_delivered;
    }

    // -------------------------------------------------------------------------
    //! Moves the carried part by @p_dt, unless the resource failed or the
    //! belt is jammed.
    // -------------------------------------------------------------------------
    void simulate(robotik::SimulatedCell& p_cell, robotik::Seconds p_dt);

private:

    std::string m_part;
    std::string m_delivered;
    //! Points left to reach, the next one first.
    std::vector<robotik::Vector3> m_path;
    bool m_running = false;
    bool m_jammed = false;
};

// ****************************************************************************
//! Convey(part, feeder, zone): the belt pushes the part off the
//! feeder, across to the lane of the zone, and down the lane to the believed
//! centre of the zone.
// ****************************************************************************
class ConveySkill final: public robotik::CellSkill
{
public:

    ConveySkill(Conveyor& p_conveyor,
                std::string p_part,
                std::string p_feeder,
                std::string p_zone);

    void reset() override
    {
        m_started = false;
    }

    robotik::Status tick(robotik::CellContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::CellContext& p_context) override;

private:

    Conveyor& m_conveyor;
    std::string m_part;
    std::string m_feeder;
    std::string m_zone;
    bool m_started = false;
};

} // namespace dual_arm
