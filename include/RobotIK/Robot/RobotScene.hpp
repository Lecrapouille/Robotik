// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotScene.hpp
//! Draws one robot in the entity world of Compages: its links follow the
//! joints and the true base, its sensors show their readings. The robot runs
//! without it; the simulator adds it.
//!
//! @par Contract
//! - Promises: after each step of the runtime, the link entities sit at the
//!   measured joints and the root entity at the true base; each new sensor
//!   reading is set on the entity of the sensor link.
//! - Expects: the runtime outlives the scene (the scene removes itself from
//!   the runtime when it is destroyed).
//! - Errors: a URDF or tool that cannot be drawn throws
//!   @c std::runtime_error.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/ToolMount.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/SceneHooks.hpp"
#include "RobotIK/Robot/SceneView.hpp"

#include "Compages/World/Entity.hpp"

#include <cstdint>
#include <string_view>
#include <vector>

namespace compages::world
{
class World;
}

namespace robotik
{

class RobotRuntime;

// ****************************************************************************
//! The drawn side of a robot: entities in the Compages world.
//!
//! Why: a motor program needs the joints, not a scene graph. The runtime
//! keeps the robot, this class keeps its picture, so the runtime builds
//! without Compages World (see ROADMAP-TEMPS-REEL.md, phase P1).
//!
//! How: build it on a runtime; it loads the robot (and its tool) into the
//! world and hooks itself on the runtime (@ref RobotRuntime::setScene).
//! From tests/Robot/TestRobotScene.cpp:
//! @code
//! robotik::RobotRuntime runtime(urdf);
//! compages::world::World world;
//! robotik::RobotScene scene(world, runtime);
//! runtime.step(0.01_s);
//! compages::world::Entity link = scene.getJointLink(robotik::JointId{ 0 });
//! @endcode
//!
//! Limits: one scene per runtime. The objects of a cell (props, bodies) are
//! drawn by the cell, not here; this scene only casts rays through them.
// ****************************************************************************
class RobotScene final: public SceneHooks
{
public:

    // -------------------------------------------------------------------------
    //! Loads the robot of @p p_runtime (and its tool) into the world and
    //! hooks the scene on the runtime.
    //! @param p_world ECS world receiving the entities.
    //! @param p_runtime The robot to draw; it must outlive the scene.
    //! @param p_view Rendering hooks (meshes, materials), or null.
    //! @throws std::runtime_error if the robot or the tool cannot be loaded.
    // -------------------------------------------------------------------------
    RobotScene(compages::world::World& p_world,
               RobotRuntime& p_runtime,
               SceneView* p_view = nullptr);

    RobotScene(RobotScene const&) = delete;
    RobotScene& operator=(RobotScene const&) = delete;
    ~RobotScene() override;

    // -------------------------------------------------------------------------
    //! Moves the link entities to the measured joints and the root to the
    //! true base, then updates the world transforms.
    //! @param p_runtime The runtime of this scene.
    // -------------------------------------------------------------------------
    void followRobot(RobotRuntime const& p_runtime) override;

    // -------------------------------------------------------------------------
    //! Sets each new sensor reading on the entity of the sensor link.
    //! @param p_runtime The runtime of this scene.
    // -------------------------------------------------------------------------
    void publishReadings(RobotRuntime const& p_runtime) override;

    // -------------------------------------------------------------------------
    //! Casts a ray through the boxes of the world (entities with a
    //! @c ecs::Shape, decorations excepted).
    //! @copydetails SceneHooks::raycast
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length> raycast(Vector3 const& p_origin,
                                                Vector3 const& p_direction,
                                                Length p_max) const override;

    // -------------------------------------------------------------------------
    //! @param p_name Link name.
    //! @return The drawn entity of a link, to hang something on it (a
    //!   marker, a camera); an empty handle when there is no such link.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity
    getLink(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! @return The world of entities that draws the robot and its objects.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::World& getWorld() const
    {
        return m_world;
    }

    // -------------------------------------------------------------------------
    //! @return The entity of the robot base: the links hang under it, and
    //!   it follows the true base.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity getRoot() const
    {
        return m_root;
    }

    // -------------------------------------------------------------------------
    //! @return The drawn link entity that carries joint @p_joint.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity getJointLink(JointId p_joint) const
    {
        return m_links[p_joint];
    }

    // -------------------------------------------------------------------------
    //! @return Rotation from the URDF frame (Z-up, the world frame of
    //!   RobotIK) to the Compages frame (Y-up) the entities are drawn in.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::Quatf const& getUrdfFrame() const
    {
        return m_world_from_urdf;
    }

private:

    //! Entity of a sensor and the rank of the last reading set on it.
    struct Holder
    {
        compages::world::Entity entity;
        std::uint64_t sequence = 0;
        bool resolved = false;
    };

    // -------------------------------------------------------------------------
    //! Writes the measured joints to the joint components of the links.
    // -------------------------------------------------------------------------
    void publishJoints(JointSet const& p_joints) const;

    // -------------------------------------------------------------------------
    //! The entity of a sensor link, found once: the root for an empty name.
    // -------------------------------------------------------------------------
    compages::world::Entity holderOf(Holder& p_holder,
                                     std::string const& p_link) const;

    //! ECS world holding the entities.
    compages::world::World& m_world;
    //! The robot drawn.
    RobotRuntime& m_runtime;
    //! Root entity (the links hang under it).
    compages::world::Entity m_root;
    //! Compages draws with Y pointing up. Robot models, Pinocchio and MuJoCo
    //! use Z pointing up. Place the robot under this rotation.
    //! @ref followRobot combines it with the true base.
    compages::Quatf m_world_from_urdf{};
    //! Link entity of each joint, indexed by @ref JointId.
    std::vector<compages::world::Entity> m_links;
    //! Entity of each sensor, indexed like the sensor set.
    std::vector<Holder> m_holders;
};

} // namespace robotik
