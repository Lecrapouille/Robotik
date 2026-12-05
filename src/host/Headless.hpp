// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Headless.hpp
//! Runs a scenario, every case of an experiment, or a factory without a
//! window: the whole of robotik-run, also reached by robotik-sim --headless.
//!
//! @par Contract
//! - Promises: the same options, output and exit code from both hosts:
//!   0 when every run passed its assertions, 2 when one failed, 1 when a
//!   file or a plugin could not be loaded.
//! - Expects: the arguments of a command line, the program name first.
// ****************************************************************************

#pragma once

namespace robotik::host
{

// ----------------------------------------------------------------------------
//! Reads the command line and plays the runs it names (see the file).
//! @code
//! // src/run/main.cpp
//! int main(int argc, char** argv)
//! {
//!     return robotik::host::runHeadless(argc, argv, "robotik-run");
//! }
//! @endcode
//! @param argc Number of arguments, the program name included.
//! @param argv The arguments; argv[0] is not read.
//! @param p_program Name written in the usage and the error messages.
//! @return The exit code of the program.
// ----------------------------------------------------------------------------
[[nodiscard]] int runHeadless(int argc, char** argv, char const* p_program);

} // namespace robotik::host
