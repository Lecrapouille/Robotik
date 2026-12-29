// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "runtime/Robot/JointValues.hpp"

namespace robotik
{

// -----------------------------------------------------------------------------
Result<JointValues> toValues(Robot const& p_robot,
                             JointPosture const& p_posture)
{
    JointSet const& joints = p_robot.getJoints();
    JointValues values;
    auto const add = [&](auto const& p_named, bool p_slides) -> Result<void>
    {
        for (auto const& [name, value] : p_named)
        {
            JointId const id = joints.find(name);
            if (id == NO_JOINT || joints.isPrismatic(id) != p_slides)
            {
                return failure("robot '" + p_robot.getId() + "' has no " +
                               (p_slides ? "sliding" : "turning") + " joint " +
                               name);
            }
            values.emplace_back(id, value.value());
        }
        return success();
    };
    ROBOTIK_TRY(add(p_posture.angles, false));
    ROBOTIK_TRY(add(p_posture.lengths, true));
    return values;
}

} // namespace robotik
