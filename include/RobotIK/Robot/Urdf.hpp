// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Urdf.hpp
//! The model of a robot (URDF) as a text: the content of a file, or a text
//! that the program holds.
//!
//! A URDF gives the links and the joints of a robot. A simulation reads it from
//! an asset pack. The program of a robot in service may hold it instead, so
//! that no file on the robot can be lost or changed
//! (doc/guides/compile-a-robot.md).
//!
//! @par Contract
//! - Not real time: a text is read once, when the robot is built.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <filesystem>
#include <string>

namespace robotik
{

// ****************************************************************************
//! A robot model, before anybody reads it.
//!
//! @code
//! // robots::base::URDF is a text written by robotik-gen.
//! team.addRobot("base", robotik::Urdf{ robots::base::URDF });
//! @endcode
// ****************************************************************************
struct Urdf
{
    //! The XML text.
    std::string text;
    //! The file it comes from, for the messages; empty for a text of the
    //! program.
    std::filesystem::path file{};
};

// ----------------------------------------------------------------------------
//! @param p_file A URDF file.
//! @return Its text, or why it cannot be read.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Urdf> loadUrdf(std::filesystem::path const& p_file);

// ----------------------------------------------------------------------------
//! @return How a message names the model: @c "URDF 'arm.urdf'", or
//!   @c "the URDF of the program".
// ----------------------------------------------------------------------------
[[nodiscard]] std::string nameOf(Urdf const& p_urdf);

} // namespace robotik
