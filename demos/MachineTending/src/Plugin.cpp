// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TendingScenario.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

// ****************************************************************************
//! The plugin: the same cell for every scenario; the GRAFCET of the
//! scenario gives the order of the work, its parameters the durations.
// ****************************************************************************
class MachineTendingPlugin final: public robotik::ScenarioPlugin
{
public:

    // -----------------------------------------------------------------------------
    //! The id must match plugin.id in plugin.yaml.
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.machine_tending" };
    }

    // -----------------------------------------------------------------------------
    //! The same logic for every scenario, but one.
    MachineTendingPlugin()
        : ScenarioPlugin(robotik::logic<TendingScenario>(),
                         { { "johnson", robotik::logic<JobsScenario>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(MachineTendingPlugin)
