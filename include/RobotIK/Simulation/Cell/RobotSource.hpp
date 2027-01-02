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

#include <filesystem>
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
    //! The C++ text, in the namespace @c robots::<id>. It needs librobotik-runtime
    //! alone: the model of the robot (@c URDF, for @ref Urdf), the function
    //! @c configure(RobotRuntime&), the structure @c Joints with a typed handle
    //! for each moving joint, and the function @c bind(JointSet const&) that
    //! fills it. Above them, the class @c View with a method for each joint,
    //! each device and each link, the structure @c Posture, the function
    //! @c view(Robot&) that makes the view, @c hardware() for the driver, and
    //! the function @c create(RoboticCell&, driver) that does all at once.
    std::string text;
    //! What the description has and the text does not: a tool that cannot be
    //! written in the model, and its devices. The program of the robot adds them.
    std::vector<std::string> left_out{};
    //! The robot files and the model it comes from: when one of them changes,
    //! the header is old. The world file is not in the list.
    std::vector<std::filesystem::path> files{};
};

// ----------------------------------------------------------------------------
//! @param p_world The world of the robot.
//! @param p_robot Its id; empty: the only robot of the world.
//! @param p_origin The file it comes from, written in the header.
//! @param p_namespace Its namespace in @c robots; empty: the id, with @c _ for
//!   what C++ does not accept in a name.
//! @return The header; fails for an unknown robot, when the world has several
//!   and no id is given, or when the namespace is a word of C++ or the one of
//!   another robot of this world.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<RobotSource>
writeRobotSource(CellDesc const& p_world,
                 std::string_view p_robot,
                 std::string_view p_origin,
                 std::string_view p_namespace = {});

// ----------------------------------------------------------------------------
//! Writes the C++ of all the robots of a world: the ones of a real cell, and the
//! view of the same cell in a simulation.
//!
//! In the namespace @c cells::<id>: one namespace per robot, with what
//! @ref writeRobotSource writes; the structure @c View with one field per robot;
//! the function @c create(RoboticCell&, Drivers) that makes them on hardware; the
//! ids of the objects (@c objects::cube); and @c WORLD, the file that
//! @c robotik::simulate reads.
//! @param p_world The world.
//! @param p_path Its file, as the program will read it.
//! @param p_namespace Its namespace in @c cells; empty: the id of the world.
//! @return The header; fails without a robot, or when two parts have one name.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<RobotSource>
writeCellSource(CellDesc const& p_world,
                std::string_view p_path,
                std::string_view p_namespace = {});

// ----------------------------------------------------------------------------
//! Writes the rule that tells make when a file is old, as a compiler does with
//! its option @c -MMD.
//! @param p_target The file made.
//! @param p_files What it comes from. A file that is removed later stops
//!   nothing: make then makes the target again.
//! @return The text of a @c .d file, to include in a Makefile.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string
writeMakeRule(std::filesystem::path const& p_target,
              std::vector<std::filesystem::path> const& p_files);

} // namespace robotik
