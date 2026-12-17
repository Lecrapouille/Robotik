// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SceneHooks.hpp
//! What a drawn scene hooks on a robot runtime: it follows the robot after
//! each move, shows the sensor readings, and lets the rays of a sensor hit
//! the objects it draws.
//!
//! A robot runs without a scene: on hardware, in a test, in the real-time
//! core. The simulator adds one (@ref robotik::RobotScene) with
//! @ref robotik::RobotRuntime::setScene. The runtime knows only this
//! interface, so it builds and links without the entity world of Compages.
//!
//! @par Contract
//! - Promises: the runtime calls @ref robotik::SceneHooks::followRobot after
//!   the kinematics of each move and before the sensors sample, then
//!   @ref robotik::SceneHooks::publishReadings after the sensors.
//! - Expects: the scene lives shorter than the runtime, or is removed with
//!   @c setScene(nullptr) first.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <optional>

namespace robotik
{

class RobotRuntime;

// ****************************************************************************
//! Hooks of a drawn scene on a robot runtime.
//!
//! Why: the runtime moves the robot and reads its sensors; drawing it is
//! another job, done only in the simulator. The runtime calls these hooks
//! when one is set, and does nothing otherwise.
//!
//! How: a scene derives from this class and is given to
//! @ref RobotRuntime::setScene. From tests/Robot/TestRobotScene.cpp:
//! @code
//! robotik::RobotRuntime runtime(urdf);          // no world: a motor program
//! compages::world::World world;
//! robotik::RobotScene scene(world, runtime);    // the simulator draws it
//! runtime.step(0.01_s);                         // the links follow
//! @endcode
//!
//! Limits: one scene per runtime. The hooks run in the step of the robot:
//! they are not for the real-time core.
// ****************************************************************************
class SceneHooks
{
public:

    virtual ~SceneHooks() = default;

    // -------------------------------------------------------------------------
    //! The robot moved (step, posture, reset, start pose): draw its links
    //! and its base where they are now. Called before the sensors sample,
    //! so that what they see is up to date.
    //! @param p_runtime The runtime that moved.
    // -------------------------------------------------------------------------
    virtual void followRobot(RobotRuntime const& p_runtime) = 0;

    // -------------------------------------------------------------------------
    //! The sensors sampled: show their new readings (on the entity of their
    //! link, for a viewer or a logger).
    //! @param p_runtime The runtime whose sensors sampled.
    // -------------------------------------------------------------------------
    virtual void publishReadings(RobotRuntime const& p_runtime) = 0;

    // -------------------------------------------------------------------------
    //! Casts a ray through the objects of the scene that have no physics (a
    //! range scanner sees them too).
    //! @param p_origin Start of the ray, in the world.
    //! @param p_direction Unit direction, in the world.
    //! @param p_max Longest distance.
    //! @return The distance to the first object hit, or nothing.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::optional<Length>
    raycast(Vector3 const& p_origin,
            Vector3 const& p_direction,
            Length p_max) const = 0;
};

} // namespace robotik
