// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StationScenario.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

//! The plugin: the same station logic for both cells; the scenario parameters
//! give each its pace.
using FactoryLinePlugin =
    robotik::LogicPlugin<StationScenario, "robotik.factory_line">;

ROBOTIK_EXPORT_PLUGIN(FactoryLinePlugin)
