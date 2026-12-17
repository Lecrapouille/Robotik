// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "LookLogic.hpp"
#include "WatchLogic.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

// ****************************************************************************
//! The plugin: one scenario, one scenario logic.
// ****************************************************************************
class WebcamPlugin final: public robotik::ScenarioPlugin
{
public:

    // -------------------------------------------------------------------------
    //! The id must match plugin.id in plugin.yaml.
    // -------------------------------------------------------------------------
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.webcam" };
    }

    // -------------------------------------------------------------------------
    //! Scenario id (as in plugin.yaml) -> the scenario logic it runs.
    // -------------------------------------------------------------------------
    WebcamPlugin()
        : ScenarioPlugin({ { "watch", robotik::logic<WatchLogic>() },
                           { "look", robotik::logic<LookLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(WebcamPlugin)
