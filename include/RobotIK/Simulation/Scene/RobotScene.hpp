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
//! Why apart from the robot: a robot on hardware has no 3D world, and
//! librobotik-runtime must not need Compages. So the robot does not know how it is
//! drawn; the scene reads it after each step.
//!
//! @par Contract
//! - Promises: after each step of the scene or cell, the link entities sit at the
//!   measured joints and the root entity at the true base; each new sensor
//!   reading is set on the entity of the sensor link.
//! - Expects: the runtime outlives the scene (one scene per runtime).
//! - The world is the same with or without a view: the links carry what they
//!   look like as data (Compages @c UrdfVisuals), which a view draws.
//! - Errors: a URDF or tool that cannot be loaded throws
//!   @c std::runtime_error.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Hal/ToolMount.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

#include "Compages/Core/NotCopiable.hpp"
#include "Compages/World/Entity.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace compages::world
{
class World;
}

namespace robotik
{

// ****************************************************************************
//! The drawn side of a robot: entities in the Compages world.
//!
//! Why: a motor program needs the joints, not a scene graph. The runtime
//! keeps the robot, this class keeps its picture, so the runtime builds
//! without Compages World (see ROADMAP-TEMPS-REEL.md, phase P1).
//!
//! How: build it on a runtime; it loads the robot (and its tool) into the
//! world. Call @ref step for one robot. A cell updates all scenes together.
//! From tests/Robot/TestRobotScene.cpp:
//! @code
//! robotik::RobotRuntime runtime(urdf);
//! compages::world::World world;
//! robotik::RobotScene scene(world, runtime);
//! robotik::require(runtime.activate());
//! scene.step(0.01_s);
//! compages::world::Entity link = scene.jointLink(robotik::JointId{ 0 });
//! @endcode
//!
//! Why the scene is not told by the runtime: the runtime has no pointer to
//! its scene, so a runtime on hardware carries no drawing code and no
//! hook. The price is that whoever moves the robot outside a step (a
//! @c RobotRuntime::hold, @c reset or @c setStartPose) also refreshes the
//! scene: @ref followRobot then @c World::update. @ref SimulatedCell does it
//! after its own resets.
//!
//! Limits: one scene per runtime. The objects of a cell (props, bodies) are
//! drawn by the cell, not here; this scene only casts rays through them. A
//! direct @c RobotRuntime::step leaves the drawing where it was.
// ****************************************************************************
class RobotScene final: private compages::NotCopiable
{
public:

    // ************************************************************************
    //! How @ref open builds the robot. Every field has a default: an
    //! empty setup gives a bolted robot, without tool, simulated by MuJoCo.
    // ************************************************************************
    struct Setup
    {
        //! Tool model file and mounting links. No tool is mounted by default,
        //! as for a hexapod or a mobile base.
        ToolMount tool{};
        //! Position held at the start and at each reset; the joints not
        //! named stay at zero.
        JointPosture home{};
        //! The MuJoCo physics (free base, floor, friction, time step...);
        //! @c std::nullopt for none: the joints then move only when the
        //! code places them (kinematics, tests of sensors).
        std::optional<MujocoOptions> physics = MujocoOptions{};
        //! Creates an alternative to MuJoCo, such as a motor driver or a
        //! simpler movement model. It receives the robot model file and tool
        //! settings. When provided, @ref physics is ignored. Empty by default.
        std::function<std::unique_ptr<RobotBackend>(
            std::filesystem::path const& p_urdf,
            ToolMount const& p_tool)>
            backend{};
        //! Adds the sensors and the actuators. It is called before the physics
        //! or the driver is connected, because these read the devices. No
        //! device can be added after @ref open: the robot is then active.
        std::function<void(RobotRuntime& p_robot)> devices{};
    };

    // -------------------------------------------------------------------------
    //! Load a robot, mount its tool and connect its physics or driver. Send
    //! commands that hold its home position, then start it. The robot returned
    //! is active: call @ref step, nothing else.
    //!
    //! From doc/examples/10-ReadSensor.cpp:
    //! @code
    //! std::unique_ptr<robotik::RobotScene> arm =
    //!     robotik::require(robotik::RobotScene::open(
    //!         "robotik.robots.generic.arm6.robot_6axis",
    //!         { .devices = [&](robotik::RobotRuntime& p_robot)
    //!           { p_robot.addSensor<robotik::Imu>("imu", config); } }));
    //! robotik::Imu const& imu = arm->robot().requireSensor<robotik::Imu>("imu");
    //! @endcode
    //! @param p_model URDF file, or a model name of an asset pack
    //!   (@c robotik.robots.generic.arm6.robot_6axis, see @ref AssetResolver).
    //! @param p_setup Tool, home position and physics.
    //! @return The robot, or why it could not be loaded.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<RobotScene>>
    open(std::string const& p_model, Setup const& p_setup);

    // -------------------------------------------------------------------------
    //! @copydoc open(std::string const&, Setup const&)
    //! With the default @ref Setup: a bolted robot, no tool, MuJoCo.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<RobotScene>>
    open(std::string const& p_model);

    // -------------------------------------------------------------------------
    //! Makes a duration of simulated time pass: @ref step, as many times as
    //! necessary. It does not wait for the clock of the computer, so 4 s of
    //! simulation take some milliseconds. To read a sensor or to give a command
    //! between two steps, call @ref step in a loop of your own.
    //! @param p_duration Simulated time.
    //! @param p_dt Time of one step.
    //! @return Why the robot stopped before the end, if it did.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> run(Seconds p_duration,
                                   Seconds p_dt = Seconds(0.01));

    //! The robot and driver bound to this scene.
    [[nodiscard]] Robot& robot()
    {
        return m_runtime.robot();
    }
    [[nodiscard]] Robot const& robot() const
    {
        return std::as_const(m_runtime).robot();
    }
    [[nodiscard]] RobotRuntime& runtime()
    {
        return m_runtime;
    }
    [[nodiscard]] RobotRuntime const& runtime() const
    {
        return m_runtime;
    }

    // -------------------------------------------------------------------------
    //! What a view attaches to, for a scene made by @ref open. A robot of a
    //! cell is drawn with its cell: use the feed of the cell.
    //! @throws std::logic_error for a robot of a cell.
    // -------------------------------------------------------------------------
    [[nodiscard]] SceneFeed& feed();

    // -------------------------------------------------------------------------
    //! Loads the robot of @p p_runtime (and its tool) into the world.
    //! @param p_world ECS world receiving the entities.
    //! @param p_runtime The robot to draw; it must outlive the scene.
    //! @throws std::runtime_error if the robot or the tool cannot be loaded.
    // -------------------------------------------------------------------------
    RobotScene(compages::world::World& p_world, RobotRuntime& p_runtime);

    ~RobotScene();

    // -------------------------------------------------------------------------
    //! Runs one robot and updates its world before sampling the sensors:
    //! @c RobotRuntime::move, @ref followRobot, @c World::update,
    //! @c RobotRuntime::sense, @ref publishReadings. The sensors then see the
    //! world of this step. Use the cell's step instead when several robots
    //! share the world: each robot must move before the world is updated.
    //! It never starts the robot: @ref open did it, and a scene built on a
    //! runtime leaves @c RobotRuntime::activate to the owner of that runtime.
    //! @return The status of the runtime. With @c NOT_ACTIVE or
    //!   @c INVALID_PERIOD, the scene did not change.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Copies the measured joints and the true base into the entities, and
    //! gives the range scanners of the robot the objects of the scene
    //! (@c RangeScanner::setObstacleQuery). Call it after all robots have
    //! moved, and after moving the robot outside a step. The world
    //! transforms are computed by their readers (a view, a picture, a range
    //! scanner) with @c World::update, which does nothing when nothing moved.
    // -------------------------------------------------------------------------
    void followRobot();

    // -------------------------------------------------------------------------
    //! Sets each new sensor reading on the entity of the sensor link.
    // -------------------------------------------------------------------------
    void publishReadings();

    // -------------------------------------------------------------------------
    //! Casts a ray through the boxes of the world (entities with a
    //! @c ecs::Shape, decorations excepted).
    //! Returns the nearest hit in world coordinates, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length> raycast(Vector3 const& p_origin,
                                                Vector3 const& p_direction,
                                                Length p_max) const;

    // -------------------------------------------------------------------------
    //! @param p_name Link name.
    //! @return The drawn entity of a link, to hang something on it (a
    //!   marker, a camera); an empty handle when there is no such link.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity link(std::string_view p_name) const;

    // -------------------------------------------------------------------------
    //! @return The world of entities that draws the robot and its objects.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::World& world() const
    {
        return m_world;
    }

    // -------------------------------------------------------------------------
    //! @return The entity of the robot base: the links hang under it, and
    //!   it follows the true base.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity root() const
    {
        return m_root;
    }

    // -------------------------------------------------------------------------
    //! @return The drawn link entity that carries joint @p_joint.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::Entity jointLink(JointId p_joint) const
    {
        return m_links[p_joint];
    }

    // -------------------------------------------------------------------------
    //! @return Rotation from the URDF frame (Z-up, the world frame of
    //!   RobotIK) to the Compages frame (Y-up) the entities are drawn in.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::Quatf const& urdfFrame() const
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
    //! Copies the base and joints without binding any sensors.
    // -------------------------------------------------------------------------
    void copyPose();

    // -------------------------------------------------------------------------
    //! Writes the measured joints to the joint components of the links.
    // -------------------------------------------------------------------------
    void publishJoints(JointSet const& p_joints) const;

    // -------------------------------------------------------------------------
    //! The entity of a sensor link, found once: the root for an empty name.
    // -------------------------------------------------------------------------
    compages::world::Entity holderOf(Holder& p_holder,
                                     std::string const& p_link) const;

    //! World of a scene made by @ref open; null in a cell, which lends its own.
    std::unique_ptr<compages::world::World> m_owned_world;
    //! Robot of a scene made by @ref open; null in a cell.
    std::unique_ptr<RobotRuntime> m_owned_runtime;
    //! What a view attaches to; null in a cell, which has one feed for all.
    std::unique_ptr<SceneFeed> m_feed;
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
    std::size_t m_bound = 0; //!< Sensors already checked for scanners.
};

// ----------------------------------------------------------------------------
//! Opens a simulated robot that the program knows at the build, with the class
//! that @c robotik-gen wrote for it. The robot has the posture, the actuators and
//! the sensors of its world file, and MuJoCo for its physics.
//!
//! From doc/examples/02-MoveJoint.cpp:
//! @code
//! // scene: std::unique_ptr<robotik::RobotScene>, arm: robots::arm6::View
//! auto const [scene, arm] =
//!     robotik::require(robotik::simulate<robots::arm6::View>());
//! arm.shoulder().moveTo(0.3_rad);
//! robotik::require(scene->run(4.0_s));
//! @endcode
//!
//! Limits: one robot alone, whose model is in an asset pack. Its tool, if it is
//! another entity of the world file, is refused: open the world instead
//! (@c Simulation::openWorld).
//! @tparam View The generated class.
//! @param p_setup What changes for this program: no physics, one more sensor.
//!   Its @c devices are added after those of the world file.
//! @return The scene, which owns the robot, and the robot by the names of its
//!   parts, which must not live longer than the scene; or why not.
// ----------------------------------------------------------------------------
template <class View>
    requires requires { View::Source::model(); }
[[nodiscard]] Result<std::pair<std::unique_ptr<RobotScene>, View>>
simulate(RobotScene::Setup p_setup = {})
{
    p_setup.devices = [more = std::move(p_setup.devices)](RobotRuntime& p_robot)
    {
        // open() turns what is thrown here into its own failure.
        require(View::Source::configure(p_robot));
        if (more)
        {
            more(p_robot);
        }
    };
    ROBOTIK_TRY_LET(scene, RobotScene::open(View::Source::model(), p_setup));
    ROBOTIK_TRY_LET(view, View::Source::view(scene->robot()));
    return std::pair<std::unique_ptr<RobotScene>, View>(std::move(scene), view);
}

} // namespace robotik
