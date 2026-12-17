// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Trajectory.hpp
//! Reads and writes a file of saved robot targets. The shared target types are
//! in RobotIK/Robot/Trajectory.hpp.
//! @c saveTrajectory. The types are in RobotIK/Robot/Trajectory.hpp.
//!
//! @code
//! # Cartesian: poses of a link in the frame of a world entity.
//! trajectory:
//!   type: cartesian
//!   frame: easel.canvas_mount          # entity, entity.link, robot id; world if empty
//!   tool_frame: tcp                    # link moved; the robot work frame if empty
//!   path: linear                       # joint (default) or linear
//!   orientation: { rpy: [1.5708, 0.0, -1.5708] }   # default for every point
//!   duration: 1.0                      # default for every point; none: computed
//!   points:
//!     - [0.18, 0.12, 0.16]             # a position, default orientation
//!     - { label: end, position: [0.06, 0.08, 0.16], rpy: [1.5708, 0.0, -1.5708],
//!         duration: 2.0, seed: { joint3: 1.2 } }
//!
//! # Joint: values of named joints (rad for a joint that turns, m for one
//! # that slides: the URDF of the world says which).
//! trajectory:
//!   type: joint
//!   joints: [joint1, joint2]           # names of the list form
//!   points:
//!     - [0.0, 0.3]
//!     - { label: up, duration: 2.0, posture: { joint1: 0.5 } }   # joint2 stays
//! @endcode
//!
//! The scenario names them, relative to the package root:
//! @code
//! scenario:
//!   trajectories:
//!     red: scenarios/trajectories/red_stroke.trajectory.yaml
//! @endcode
//!
//! @par Contract
//! - Promises: @c loadTrajectory and @c saveTrajectory return a @c Result;
//!   a file written by @c saveTrajectory reads back to the same trajectory.
//! - Expects: the joints of a joint trajectory or of a seed are joints of a
//!   robot or a tool of the world (they give the unit).
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Trajectory.hpp"

#include <filesystem>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Reads a @c x.trajectory.yaml file.
//! @param p_path File to read.
//! @param p_world World of the scenario: the URDF of its robots and tools
//!   tell which joints turn (rad) and which slide (m).
//! @return The trajectory; the error names the file and the field at fault.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Trajectory> loadTrajectory(std::filesystem::path const& p_path,
                                                CellDesc const& p_world);

// ----------------------------------------------------------------------------
//! Writes a trajectory in a @c x.trajectory.yaml file (a taught one, to use
//! in a scenario). Every point is written in the map form, so no value is
//! lost.
//! @param p_path File to write; replaced if it exists.
//! @param p_trajectory Trajectory to write.
//! @return An error when the file cannot be written.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> saveTrajectory(std::filesystem::path const& p_path,
                                          Trajectory const& p_trajectory);

} // namespace robotik
