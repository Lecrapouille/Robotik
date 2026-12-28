// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotSource.hpp
//! Writes the C++ that sets up a robot, from its description in a world file.
//!
//! A simulation reads the world file each time it starts. A robot in service
//! has one body: its description does not change until somebody changes the
//! machine. Its program then has no use for a YAML reader, nor for the errors
//! of a file. The command @c robotik-gen writes a header with this file, during
//! the build, and the program of the robot calls the function it holds.
//! See doc/guides/compile-a-robot.md.
//!
//! @par Contract
//! - Promises: the same description gives the same text, and the same numbers
//!   to the last bit as the simulation reads.
//! - Expects: a description that @ref robotik::loadWorld accepted: the names
//!   and the sizes are checked there, once.
//! - Not real time: it runs on the computer that builds the program.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"

#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A generated header.
//!
//! @code
//! auto const world = robotik::loadWorld("worlds/base.world.yaml", assets);
//! auto const header =
//!     robotik::writeRobotSource(world.value(), "base", "base.world.yaml");
//! std::ofstream("Base.hpp") << header.value().text;
//! @endcode
// ****************************************************************************
struct RobotSource
{
    //! The C++ text, in the namespace @c robots::<id>. It needs librobotik-rt
    //! alone: the model of the robot (@c URDF, for @ref Urdf) and the function
    //! @c configure(RobotRuntime&).
    std::string text;
    //! What the description has and the text does not: the sensors, the tool.
    //! The program of the robot adds them.
    std::vector<std::string> left_out{};
};

// ----------------------------------------------------------------------------
//! @param p_world The world of the robot.
//! @param p_robot Its id; empty: the only robot of the world.
//! @param p_origin The file it comes from, written in the header.
//! @return The header; fails for an unknown robot, or when the world has
//!   several and no id is given.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<RobotSource> writeRobotSource(CellDesc const& p_world,
                                                   std::string_view p_robot,
                                                   std::string_view p_origin);

} // namespace robotik
