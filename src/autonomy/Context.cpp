// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <stdexcept>
#include <string>

namespace robotik
{

// -----------------------------------------------------------------------------
Vector3 toBase(RobotContext const& p_context, Vector3 const& p_belief)
{
    if (isInBaseFrame(p_context))
    {
        return p_belief;
    }
    return p_context.robot.base().pose.inverse() * p_belief;
}

// -----------------------------------------------------------------------------
Robot const* findRobot(CellContext const& p_context, std::string_view p_id)
{
    for (Robot const* robot : p_context.robots)
    {
        if (robot->id() == p_id)
        {
            return robot;
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
Robot const& requireRobot(CellContext const& p_context,
                             std::string_view p_id)
{
    if (Robot const* robot = findRobot(p_context, p_id))
    {
        return *robot;
    }
    throw std::logic_error("The cell has no robot '" + std::string(p_id) + "'");
}

// -----------------------------------------------------------------------------
Robot const& onlyRobot(CellContext const& p_context)
{
    if (p_context.robots.size() != 1U)
    {
        throw std::logic_error(
            "The cell has " + std::to_string(p_context.robots.size()) +
            " robots: name one with requireRobot(context, id)");
    }
    return *p_context.robots.front();
}

} // namespace robotik
