// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "HelloLogic.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

// -----------------------------------------------------------------------------
void HelloLogic::reset(robotik::SimulatedMission& /*p_mission*/,
                       robotik::Seed /*p_seed*/)
{
    m_ticks = 0.0;
}

// -----------------------------------------------------------------------------
void HelloLogic::act(robotik::RobotContext& /*p_context*/,
                     robotik::Seconds /*p_dt*/)
{
    m_ticks += 1.0;
}

// -----------------------------------------------------------------------------
void HelloLogic::measure(robotik::SimulatedMission const& /*p_mission*/,
                         robotik::Metrics& p_metrics) const
{
    p_metrics.set("hello.ticks", m_ticks);
}

// -----------------------------------------------------------------------------
robotik::Status HelloLogic::status(robotik::RobotContext const& p_context) const
{
    if (p_context.time >= robotik::Seconds(2.0))
    {
        return robotik::Status::SUCCESS;
    }
    return robotik::Status::RUNNING;
}
