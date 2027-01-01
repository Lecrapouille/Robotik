// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Calibration.hpp
//! What is different between two robots of the same model: the small errors of
//! their encoders. It is measured on each machine and kept in a file.
//!
//! Two robots that leave the same factory have the same model, and run the same
//! program. But an encoder is never mounted at the exact same angle: one robot
//! says 0.00 rad and the other 0.02 rad for the same posture. The calibration
//! holds these differences, and says for which machine they were measured.
//!
//! @par Contract
//! - Promises: plain data, and functions that read and write its text. No YAML:
//!   a program on a robot uses librobotik-runtime alone.
//! - Expects: @ref robotik::RobotRuntime::setCalibration checks it against the
//!   robot, and @c RobotRuntime::activate against the machine.
//! - Errors: a wrong text is a @ref Result that gives the line.
//! - Not real time: it allocates. The control cycle comes after it.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <filesystem>
#include <string>

namespace robotik
{

// ****************************************************************************
//! The calibration of one machine.
//!
//! How to measure an offset: put the joint at a position that you know (a
//! mechanical stop, a mark), read the position without calibration, then
//! @c offset = known position - position read
//! (doc/guides/calibrate-a-robot.md).
//!
//! In a file (units: @c rad for a joint that turns, @c m for one that slides):
//! @code
//! # Measured on 2027-01-01.
//! model robot_6axes
//! serial A0042
//! offset joint1 0.012 rad
//! offset joint2 -0.004 rad
//! @endcode
//! Every joint of the robot has its line, with 0 when its encoder is right: a
//! file cut in the middle is refused (@ref RobotRuntime::setCalibration).
//!
//! Limits: a gear ratio, or a motor that turns the other way, belongs to the
//! driver: it is the same for all the machines of a model.
// ****************************************************************************
struct Calibration
{
    //! Name of the model, from @c <robot name="..."> of its URDF.
    std::string model;
    //! Number of the machine, as its driver gives it
    //! (@ref RobotBackend::identity). Empty when the machine has no number that
    //! a program can read: then nobody checks that the file is the right one.
    std::string serial;
    //! What to add to the position of an encoder to get the one of the model, for
    //! every joint of the robot.
    JointPosture offsets;
};

// ----------------------------------------------------------------------------
//! @param p_text Text of a calibration file.
//! @return The calibration, or the line that is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Calibration> parseCalibration(std::string const& p_text);

// ----------------------------------------------------------------------------
//! @param p_file A calibration file.
//! @return The calibration, or why it cannot be read.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Calibration>
loadCalibration(std::filesystem::path const& p_file);

// ----------------------------------------------------------------------------
//! @return The text to write in a file; @ref parseCalibration reads it back
//!   without any change.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string toText(Calibration const& p_calibration);

} // namespace robotik
