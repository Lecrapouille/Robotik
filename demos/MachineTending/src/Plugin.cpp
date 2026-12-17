// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TendingLogic.hpp"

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
    //! Scenario id (as in plugin.yaml) -> the scenario logic it runs.
    MachineTendingPlugin()
        : ScenarioPlugin({ { "one_part", robotik::logic<TendingLogic>() },
                           { "two_parts", robotik::logic<TendingLogic>() },
                           { "wrong_order", robotik::logic<TendingLogic>() },
                           { "johnson", robotik::logic<JobsLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(MachineTendingPlugin)
