// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ModelFile.hpp
//! Gives the file of a robot model to the libraries that read files only: the
//! URDF loader of Compages and MuJoCo. Private to the simulation.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Robot.hpp"

#include <filesystem>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @return The file of the model. For a model held by the program (@ref Urdf),
//!   such as the devices of a cell, a file with its text in the folder of
//!   temporary files, written once per text.
//! @throws std::filesystem::filesystem_error if it cannot be written.
// ----------------------------------------------------------------------------
[[nodiscard]] std::filesystem::path modelFile(Robot::Model const& p_model);

} // namespace robotik
