// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/PlannerSpec.hpp"

namespace robotik
{

// ----------------------------------------------------------------------------
char const* toString(PlannerMethod p_method)
{
    switch (p_method)
    {
        case PlannerMethod::Search:
            return "search";
        case PlannerMethod::Backchaining:
            return "pabt";
    }
    return "?";
}

} // namespace robotik
