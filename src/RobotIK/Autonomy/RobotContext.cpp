// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/RobotContext.hpp"
#include "RobotIK/Robot/Robot.hpp"

namespace robotik
{

// -----------------------------------------------------------------------------
Vector3 toBase(RobotContext const& p_context, Vector3 const& p_belief)
{
    if (p_context.team.empty())
    {
        return p_belief; // A robot alone: the beliefs are in its base frame.
    }
    return p_context.robot.getBase().pose.inverse() * p_belief;
}

// -----------------------------------------------------------------------------
Robot const* findTeammate(RobotContext const& p_context, std::string_view p_id)
{
    if (p_context.robot.getId() == p_id)
    {
        return &p_context.robot;
    }
    for (Robot const* robot : p_context.team)
    {
        if (robot->getId() == p_id)
        {
            return robot;
        }
    }
    return nullptr;
}

} // namespace robotik
