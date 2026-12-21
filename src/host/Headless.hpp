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

#include "RobotIK/Simulation/Scene/SceneView.hpp"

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
//! @param p_view Makes the 3D view of each run, drawn without a window:
//!   robotik-sim --headless gives one, so that the cameras of a sensed
//!   scenario get their pictures (doc/concepts/12-simulated-and-real-sensors.md).
//!   Empty (robotik-run): no OpenGL, and a sensed scenario whose cameras
//!   need pictures does not load. The runs of an experiment are then played
//!   one after the other.
//! @return The exit code of the program.
// ----------------------------------------------------------------------------
[[nodiscard]] int runHeadless(int argc,
                              char** argv,
                              char const* p_program,
                              robotik::ViewMaker p_view = {});

} // namespace robotik::host
