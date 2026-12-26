// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidyLogic.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

// ****************************************************************************
//! The plugin: a room to keep tidy.
// ****************************************************************************
class TidyRoomPlugin final: public robotik::ScenarioPlugin
{
public:

    // -----------------------------------------------------------------------------
    //! The id must match plugin.id in plugin.yaml.
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.tidy_room" };
    }

    // -----------------------------------------------------------------------------
    TidyRoomPlugin()
        : ScenarioPlugin(
              { { "tidy_room", robotik::logic<tidy_room::TidyLogic>() },
                { "tidy_by_kind", robotik::logic<tidy_room::TidyLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(TidyRoomPlugin)
