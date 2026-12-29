// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TidyScenario.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"

//! The plugin: a room to keep tidy. Its scenarios differ by their files only.
using TidyRoomPlugin =
    robotik::LogicPlugin<tidy_room::TidyScenario, "robotik.tidy_room">;

ROBOTIK_EXPORT_PLUGIN(TidyRoomPlugin)
