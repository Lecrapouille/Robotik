// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Observers.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"

#include <algorithm>

namespace robotik::observers
{

// -----------------------------------------------------------------------------
Truth isHolding(CellContext const& p_context, Args p_args)
{
    if (p_args.size() > 1U)
    {
        Robot const* const robot = findTeammate(p_context, p_args[0]);
        return robot == nullptr ? Truth::Unknown
                                : truth(heldObject(*robot) == p_args[1]);
    }
    return truth(
        std::ranges::any_of(p_context.team,
                            [&p_args](Robot const* p_robot)
                            { return heldObject(*p_robot) == p_args[0]; }));
}

// -----------------------------------------------------------------------------
Truth isHandEmpty(CellContext const& p_context, Args p_args)
{
    if (!p_args.empty())
    {
        Robot const* const robot = findTeammate(p_context, p_args[0]);
        VacuumGripper const* const gripper =
            robot == nullptr ? nullptr : findGripper(*robot);
        return robot == nullptr
                   ? Truth::Unknown
                   : truth(gripper == nullptr || !gripper->isHolding());
    }
    Truth result = Truth::Unknown;
    for (Robot const* const robot : p_context.team)
    {
        if (VacuumGripper const* const gripper = findGripper(*robot))
        {
            if (gripper->isHolding())
            {
                return Truth::False;
            }
            result = Truth::True;
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
Truth isInside(CellContext const& p_context, Args p_args)
{
    WorldObject const* const object = p_context.beliefs.find(p_args[0]);
    WorldObject const* const place = p_context.beliefs.find(p_args[1]);
    if (object == nullptr || place == nullptr)
    {
        return Truth::Unknown;
    }
    return truth(isHolding(p_context, p_args.first(1U)) == Truth::False &&
                 isOver(*object, *place));
}

// -----------------------------------------------------------------------------
Truth isSeen(CellContext const& p_context, Args p_args)
{
    WorldObject const* const object = p_context.beliefs.find(p_args[0]);
    return truth(object != nullptr && observed(*object));
}

} // namespace robotik::observers
