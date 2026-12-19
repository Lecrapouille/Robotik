// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Robots.hpp
//! Marks the simulated objects that belong to a robot, so a viewer can find and
//! show them.
//!
//! Why: the 3D world of the simulator (an ECS world of Compages) holds robots,
//! cubes, cameras and markers as entities, which are only numbers. A panel
//! that lists the robots, or draws the waypoints of a teach pendant, needs a
//! label to find them. These components are the labels. They hold no state
//! of the robot: the joints and the sensors stay in @ref robotik::Robot, and
//! a robot on hardware has no entity at all.
//!
//! How: @ref robotik::RobotScene adds @ref robotik::ecs::RobotTag and
//! @ref robotik::ecs::RobotIdentity on the root entity of each robot when it
//! builds the scene; the teach panel of the simulator adds a
//! @ref robotik::ecs::TeachMarker per waypoint.
//!
//! @par Contract
//! - Promises: plain data, no logic.
//! - Limits: only for the viewer and the tools of the simulator. Code that
//!   decides (skills, trees) never reads them; it finds a robot with
//!   @c requireRobot(id).
// ****************************************************************************

#pragma once

#include <cstddef>
#include <filesystem>
#include <string>

namespace robotik::ecs
{

// ****************************************************************************
//! Marks the root object of a robot model as one robot in the world.
//!
//! Use it to find every robot of a world:
//!
//! @code
//! world.each<robotik::ecs::RobotTag>(
//!     [](compages::world::Entity p_root, robotik::ecs::RobotTag&) { ... });
//! @endcode
// ****************************************************************************
struct RobotTag
{
    //! Reserved for a future life cycle of the robots; always true today.
    bool alive = true;
};

// ****************************************************************************
//! Human-readable robot id and source model path, stored next to
//! @ref RobotTag on the root entity.
//!
//! @code
//! auto const& identity = root.get<robotik::ecs::RobotIdentity>();
//! std::cout << identity.name << " from " << identity.model_path << '\n';
//! @endcode
// ****************************************************************************
struct RobotIdentity
{
    //! Name in the @c robot element of the model file.
    std::string name;
    //! Robot model file.
    std::filesystem::path model_path;
};

// ****************************************************************************
//! Marker of a teach-pendant waypoint, parented to the robot root.
//!
//! The entity pose is the recorded tool pose in the robot base frame. The
//! index matches @ref robotik::TeachPendant waypoints, so the view can draw
//! a small frame at each recorded point.
//!
//! @code
//! marker.add<robotik::ecs::TeachMarker>(robotik::ecs::TeachMarker{ 3 });
//! @endcode
// ****************************************************************************
struct TeachMarker
{
    //! Index of the waypoint in the teach pendant list.
    std::size_t index = 0;
};

} // namespace robotik::ecs
