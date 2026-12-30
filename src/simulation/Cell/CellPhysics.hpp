// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CellPhysics.hpp
//! Builds the simulated physics of a cell once, and gives each robot its
//! simulated driver. Private to the core: @ref robotik::SimulatedCell calls it
//! from @c connect.
//!
//! @par Contract
//! - Promises: one physics for the whole cell (MuJoCo, or the world of
//!   another simulator); every robot of the team is connected to it, through
//!   the names of its own bodies (a prefix per robot, none for the first).
//! - Expects: the team has its robots and the entities their start poses.
//! - Errors: a model that cannot be loaded, or a rigid container with a
//!   random start, throws @c std::runtime_error.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"

#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace robotik
{

class GraspModel;

// ****************************************************************************
//! An entity of the world file as the physics needs it.
// ****************************************************************************
struct PhysicsEntity
{
    //! What the world file says.
    EntityDesc const* spec = nullptr;
    //! Start pose in the world frame, its attachment resolved.
    Pose nominal{ Vector3::ZERO, Quaternion{} };
    //! Bodies of the entity in the physics (a tool), or null.
    std::unordered_set<std::string> const* links = nullptr;
};

// ****************************************************************************
//! What the physics of a cell gives back to the cell.
// ****************************************************************************
struct CellPhysics
{
    //! The world of another simulator; null with MuJoCo.
    std::shared_ptr<ExternalWorld> external;
    //! How the grippers hold the rigid props (welds); null without rigid
    //! prop.
    std::unique_ptr<GraspModel> rigid_grasp;
};

// -----------------------------------------------------------------------------
//! Builds the physics of a cell and connects every robot of @p p_team to
//! it; with no robot, the devices of the team host it.
//! @param p_desc The cell: robots, bodies, props, physics backend.
//! @param p_options MuJoCo options chosen by the scenario logic.
//! @param p_team The robots to connect; none has a backend yet.
//! @param p_entities The entities of the world file, in file order.
//! @return The external world, or the rigid grasp model.
// -----------------------------------------------------------------------------
[[nodiscard]] CellPhysics
connectPhysics(CellDesc const& p_desc,
               MujocoOptions p_options,
               RoboticCell& p_team,
               std::vector<PhysicsEntity> const& p_entities);

// -----------------------------------------------------------------------------
//! @return The prefix of the names of robot @p p_id in the shared physics:
//!   empty for the first robot (the host), @c "<id>/" for the others.
// -----------------------------------------------------------------------------
[[nodiscard]] std::string physicsPrefix(RoboticCell const& p_team,
                                        std::string_view p_id);

// -----------------------------------------------------------------------------
//! @return The wheels of the mobile base actuator of robot @p p_spec (the
//!   layout of its robot file and the names of its wheel joints), or nothing
//!   when the robot has no mobile base. One base per robot: the first.
// -----------------------------------------------------------------------------
[[nodiscard]] std::optional<ChainOptions::Rollers>
mobileBaseOf(RoboticCell const& p_team, EntityDesc const& p_spec);

// -----------------------------------------------------------------------------
//! @return The robot that carries @p p_spec: a robot itself, the robot a
//!   tool is mounted on, else the host of the physics (a body, a prop).
// -----------------------------------------------------------------------------
[[nodiscard]] RobotRuntime const& ownerOf(RoboticCell const& p_team,
                                          EntityDesc const& p_spec);

} // namespace robotik
