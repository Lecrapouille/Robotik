// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file World.hpp
//! Reads a world file, which describes what exists before a run starts.
//!
//! The data it fills (@ref robotik::CellDesc) is plain C++ in the Task
//! layer; this file only knows the YAML format below.
//!
//! A world file lists the objects present in the scene. Each robot model file
//! describes its parts and joints. The world gives each copy its name, position
//! and attachment.
//!
//! An entity may name a robot of a robot file (@c x.robot.yaml: model, home,
//! sensors, actuators) with @c use:, a robot id of a pack or the path of a
//! file of the package. A robot may itself use another one. Fields are
//! written over the robot used: maps merge key by key, a null value removes
//! a key (doc/reference/02-world-file.md). Device names are unique on one
//! robot only: the resource of a device is @c <robot>.<device>.
//!
//! @code
//! world:
//!   id: painting_lab
//!   floor: { friction: 0.8 }
//!   entities:
//!     - id: robot
//!       type: robot                       # the controlled robot (one)
//!       model: robotik.robots.generic.arm6.robot_6axis
//!       home: { joint2: 0.3, joint3: 1.3, joint5: 1.54 }
//!       sensors:
//!         wrist_camera: { type: camera, parent: link6, fov: 70 }
//!       actuators:
//!         arm: { type: joint_group }
//!     - id: brush
//!       type: tool                        # keeps its identity once mounted
//!       model: robotik.tools.default
//!       attach: { parent: robot.flange, frame: tool_mount }
//!     - id: easel
//!       type: body                        # simulated rigid body
//!       model: robotik.painter.easel
//!       physics: free                     # free | fixed
//!       pose: { position: [0.65, 0.0, 0.0], rpy: [0.0, 0.0, 3.14159] }
//!     - id: canvas
//!       type: body
//!       shape: { type: box, size: [0.02, 0.40, 0.50] }
//!       mass: 0.5
//!       attach:
//!         parent: easel.canvas_mount
//!         transform: { position: [0.011, 0.0, 0.251] }
//!     - id: red_cube
//!       type: prop                        # moved by the grasp system only
//!       shape: { type: box, size: [0.04, 0.04, 0.04] }
//!       pose: { position: [0.40, 0.20, 0.02] }
//!       randomize: { x: [-0.02, 0.02], y: [-0.02, 0.02] }
//! @endcode
//!
//! Frames are Z-up, in metres and radians. A tool that is not attached is in
//! storage: it is not built, but a host may mount it instead of another.
//!
//! @par Contract
//! - Promises: @c loadWorld and @c readWorld return a @c Result.
//! - Expects: paths start at the package root.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <filesystem>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Reads the @c world: node of a file.
//! @param p_world The @c world: node.
//! @param p_directory Package root; file names are relative to it.
//! @param p_assets Resolves the model names.
//! @return The world; the error names the entity and the field at fault.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<CellDesc> readWorld(ConfigNode const& p_world,
                                         std::filesystem::path const& p_directory,
                                         AssetResolver const& p_assets);

// ----------------------------------------------------------------------------
//! Reads a world file (its root holds @c world:).
//! @param p_path A @c x.world.yaml file.
//! @param p_assets Resolves the model names.
//! @return The world; the error names the file and the field at fault.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<CellDesc> loadWorld(std::filesystem::path const& p_path,
                                         AssetResolver const& p_assets);

// ----------------------------------------------------------------------------
//! Reads the @c physics: node of a scenario: the backend, the fidelity and the
//! fidelity of some entities.
//! @param p_physics Filled; a key that is absent keeps its value.
//! @param p_node The @c physics: node, or a null node.
//! @return Why a key or a word is refused.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> readPhysics(PhysicsSpec& p_physics,
                                       ConfigNode const& p_node);

// ----------------------------------------------------------------------------
//! Reads a world written as a text: a short program or a test describes its
//! robots and objects in a few lines, with the words of a world file.
//!
//! @code
//! auto cell = SimulatedCell::open(require(parseWorld(R"(
//!     physics: { fidelity: rigid }
//!     floor: true
//!     entities:
//!       - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
//!       - { id: cube, type: body, physics: free, mass: 0.1,
//!           shape: { type: box, size: [0.04, 0.04, 0.04] },
//!           pose: { position: [1, 0, 1] } })")));
//! @endcode
//! @param p_text What a world file holds under @c world: (the @c id may be
//!   absent), and the @c physics: of a scenario, since no scenario gives it
//!   here. File names are relative to the current folder; the models come from
//!   the standard packs.
//! @return The world; the error names the entity and the field at fault.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<CellDesc> parseWorld(std::string const& p_text);

} // namespace robotik
