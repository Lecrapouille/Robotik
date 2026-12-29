// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MujocoRollers.hpp
//! The passive rollers around the wheels of a Mecanum or omni base: small
//! bodies that roll freely and alone touch the floor, so the base moves by
//! friction as a real one.
//!
//! @par Contract
//! Called while the model is built, never in the control cycle. Throws
//! std::runtime_error, with the name of the joint, when the wheels of the URDF
//! are not where the mobile base puts them.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The joints that @ref addRollers met or made: their motor losses are not
//! those of an arm.
// ****************************************************************************
struct RollerJoints
{
    std::vector<std::string> passive{}; //!< Joints of the rollers.
    std::vector<std::string> hubs{};    //!< Joints of the wheels.
};

// ----------------------------------------------------------------------------
//! Hangs the rollers on the wheels of one chain. Each one turns on the line its
//! contact would slide along: its axis mixes the rim direction and the hub
//! axis, in the shares of the layout (45 degrees for (1, 1), along the rim for
//! an omni wheel).
//! @param p_host Model being built.
//! @param p_probe The same model compiled without the rollers.
//! @param p_rest Its rest position: the frames of the base and of the hubs.
//! @param p_rollers Wheels and rollers of the chain.
//! @param p_prefix What stands before the names of the chain.
//! @param p_root Body of the base in @p p_probe.
//! @param p_joints Gets the joints of the rollers and of the wheels.
//! @throws std::runtime_error A wheel joint is missing, not where the layout
//!   puts it, not horizontal, or turns the other way.
// ----------------------------------------------------------------------------
void addRollers(mjSpec* p_host,
                mjModel const& p_probe,
                mjData const& p_rest,
                ChainOptions::Rollers const& p_rollers,
                std::string const& p_prefix,
                int p_root,
                RollerJoints& p_joints);

} // namespace robotik
