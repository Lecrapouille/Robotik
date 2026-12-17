// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StationLogic.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

// ****************************************************************************
//! The plugin: the same station logic for both cells; the scenario
//! parameters give each its pace.
// ****************************************************************************
class FactoryLinePlugin final: public robotik::ScenarioPlugin
{
public:

    // -----------------------------------------------------------------------------
    //! The id must match plugin.id in plugin.yaml.
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.factory_line" };
    }

    // -----------------------------------------------------------------------------
    //! Scenario id (as in plugin.yaml) -> the scenario logic it runs.
    FactoryLinePlugin()
        : ScenarioPlugin({ { "load", robotik::logic<StationLogic>() },
                           { "weld", robotik::logic<StationLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(FactoryLinePlugin)
