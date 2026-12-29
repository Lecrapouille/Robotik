// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ScenarioHooks.hpp
//! Implement the parts of a scenario that need C++.
//! @par Contract
//! Override only the callbacks you need. Bind devices in setup, clear
//! episode state in reset, decide in act, change the world in simulate
//! and collect evidence in observe. See @ref robotik::ScenarioLogic.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
