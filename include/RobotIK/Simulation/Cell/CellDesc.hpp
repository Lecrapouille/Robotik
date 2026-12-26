// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CellDesc.hpp
//! Describes what exists in a robot work area: robots, tools, objects and
//! people. It also lists their sensors, devices and physics settings. A robot
//! work area is called a cell.
//!
//! A *cell* is the place where robots work (the word industry uses for a
//! robotised work station). This description is plain data: a program fills
//! it in a few lines, or the Package layer reads it from a world file. It is
//! what exists and is built once; what the robots must do is a
//! @ref robotik::MissionSpec.
//!
//! Frames are Z-up, in metres and radians. A tool that is not attached is in
//! storage: it is not built, but a host may mount it instead of another.
//!
//! @par Contract
//! - Promises: plain data and free functions; nothing here reads a file.
//! - Expects: entity ids are unique in the world; a robot named by a device
//!   exists.
//! - Errors: @c validate and @c mountTool return a @c Result.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/ToolMount.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Robot/Fidelity.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/RobotTeam.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A sensor carried by a robot or a tool.
//!
//! @code
//! sensors:
//!   wrist_camera: { type: camera, parent: link6, position: [0.05, 0, 0],
//!                   fov: 70, resolution: [320, 240], frequency: 15, noise:
//!                   0.01 }
//!   imu: { type: imu, parent: base_link, frequency: 200, latency: 0.002,
//!          accelerometer: { sigma: 0.02, bias: 0.05, saturation: [-160, 160]
//!          }, gyroscope: 0.001 }
//!   lidar: { type: range, parent: base_link, beams: 180, fov: 360,
//!            max_range: 10, frequency: 10, noise: { sigma: 0.01, resolution:
//!            0.001 } }
//!   wrist_ft: { type: force_torque, link: link6, frequency: 500,
//!               force: 0.5, torque: 0.02 }
//! @endcode
//! A noise channel is a standard deviation, or a @ref NoiseModel map.
//! Angles are in degrees (fov), times in seconds, lengths in metres.
// ****************************************************************************
struct SensorDesc
{
    // ------------------------------------------------------------------------
    //! Kind of sensor (@c type: in the YAML).
    // ------------------------------------------------------------------------
    enum class Type : std::uint8_t
    {
        Camera,      //!< @c camera: @ref Camera.
        Imu,         //!< @c imu: @ref Imu.
        Range,       //!< @c range: @ref RangeScanner.
        ForceTorque, //!< @c force_torque: @ref ForceTorqueSensor.
        Microphone,  //!< @c microphone: @ref Microphone.
    };

    //! Sensor name, also its resource name.
    std::string name;
    //! Kind of sensor; only the matching config below is used.
    Type type = Type::Camera;
    //! Configuration of a camera.
    CameraDesc camera;
    //! Configuration of an IMU.
    ImuDesc imu;
    //! Configuration of a range scanner.
    RangeScannerDesc range;
    //! Configuration of a force/torque sensor.
    ForceTorqueDesc force_torque;
    //! Configuration of a microphone.
    MicrophoneDesc microphone;
};

// ****************************************************************************
//! An actuator of a robot or a tool; also the name of its resource.
//!
//! @code
//! actuators:
//!   arm: { type: joint_group, joints: [joint1, joint2, joint3] }
//!   left_motor: { type: motor, joint: left_wheel_joint }
//!   vacuum: { type: vacuum, parent: tool_tip, length: 0.02 }
//!   drive: { type: mobile_base, kinematics: mecanum, radius: 0.1,
//!            half_length: 0.22, half_track: 0.25,
//!            joints: [fl_joint, fr_joint, rl_joint, rr_joint] }
//! @endcode
// ****************************************************************************
struct ActuatorDesc
{
    // ------------------------------------------------------------------------
    //! Kind of actuator (@c type: in the YAML).
    // ------------------------------------------------------------------------
    enum class Type : std::uint8_t
    {
        JointGroup, //!< @ref JointGroup.
        Motor,      //!< @ref Motor.
        Vacuum,     //!< @ref VacuumGripper.
        Speaker,    //!< @ref Speaker.
        MobileBase, //!< @ref MobileBase.
    };

    //! Actuator name, also its resource name.
    std::string name;
    //! Kind of actuator.
    Type type = Type::JointGroup;
    //! Joint group members (empty: all) or the motor joint.
    std::vector<std::string> joints;
    //! Vacuum cup link (empty: the robot work frame).
    std::string link;
    //! Flange to cup tip distance of a vacuum gripper.
    Length length{ 0.0 };
    //! Wheels of a mobile base, in the order of @ref joints.
    std::optional<WheelLayout> wheels;
    //! Links of a mobile base that slide on the floor (a ball caster): with
    //! dynamic locomotion they get a low friction.
    std::vector<std::string> casters;
    //! Highest speeds of a mobile base.
    MobileBase::Limits limits;
};

// ****************************************************************************
//! Primitive geometry of a body or a prop.
//!
//! @code
//! shape: { type: container, size: [0.20, 0.15, 0.08] }
//! color: [0.2, 0.4, 0.9]          # on the entity, next to shape
//! @endcode
// ****************************************************************************
struct ShapeDesc
{
    enum class Type : std::uint8_t
    {
        Box,       //!< Solid cuboid.
        Container, //!< Open-top bin: floor slab and four walls.
    };

    //! Box or container.
    Type type = Type::Box;
    //! Full extents along X, Y, Z (m).
    Vector3 size = Vector3(0.04, 0.04, 0.04);
    //! RGB color in [0, 1].
    std::array<float, 3> color{ 0.8F, 0.8F, 0.8F };
};

// ****************************************************************************
//! Placement of an entity relative to a frame of another one.
//!
//! @code
//! attach: { parent: robot.flange, frame: tool_mount }   # parent "robot",
//! parent_frame "flange" attach: { parent: easel.canvas_mount, transform: {
//! position: [0.011, 0, 0.251] } }
//! @endcode
// ****************************************************************************
struct Attachment
{
    //! Entity id.
    std::string parent{};
    //! Link of the parent (empty: its origin).
    std::string parent_frame{};
    //! Own link that lands on the parent frame (empty: own origin).
    std::string frame{};
    //! Offset of @ref frame in the parent frame.
    Pose transform{ Vector3::ZERO, Quaternion{} };
};

// ****************************************************************************
//! One entity of the world (see the file comment for the YAML).
//!
//! @code
//! for (robotik::EntityDesc const& e : world.entities)
//!     if (e.type == robotik::EntityDesc::Type::Prop)
//!         std::cout << e.id << " at " << e.pose.position.x << '\n';
//! @endcode
// ****************************************************************************
struct ActorDesc
{
    //! Height of the body (m); places the default @c head frame.
    Length height{ 1.75 };
    //! Radius of the body seen from above (m): @c (at a b) counts from it.
    Length radius{ 0.25 };
    //! Speed of @c walk (m/s).
    LinearVelocity walk_speed{ 1.3 };
    //! Speed of @c run (m/s).
    LinearVelocity run_speed{ 3.0 };
    //! Fastest turn (rad/s).
    AngularVelocity turn_rate{ 3.0 };
    //! Tightest circle it walks on (m). The legs keep stepping while it
    //! turns: a person does not spin on the spot.
    Length turn_radius{ 0.4 };
    //! Turn of the model about Z so that it faces +X (rad).
    Radians model_yaw{ 0.0 };
    //! Scale of the model.
    double model_scale = 1.0;
    //! Time a clip takes to fade into the next one (s).
    Seconds fade{ 0.3 };
    //! Clip of the model file for each role: idle, walk, run, talk, and any
    //! name a @c play action uses. A role without a clip plays nothing.
    std::map<std::string, std::string, std::less<>> clips;
    //! Named points of the body, in its frame (m): @c visitor.head. The
    //! @c head frame is there by default, at 93 % of the height.
    std::map<std::string, Vector3, std::less<>> frames;
};

// ****************************************************************************
struct EntityDesc
{
    // ------------------------------------------------------------------------
    //! Role of the entity (@c type: in the YAML).
    // ------------------------------------------------------------------------
    enum class Type : std::uint8_t
    {
        Robot, //!< The controlled robot.
        Tool,  //!< Hangs from the robot flange by its tool_mount link.
        Body,  //!< Rigid body simulated by the physics backend.
        Prop,  //!< Kinematic object: still unless the grasp system moves it.
        Actor, //!< A person or a vehicle moved by the story (no physics).
    };

    // ------------------------------------------------------------------------
    //! How the physics backend treats the entity (@c physics:).
    // ------------------------------------------------------------------------
    enum class Physics : std::uint8_t
    {
        None,  //!< Not in the physics backend.
        Fixed, //!< Collides, never moves.
        Free,  //!< Six degrees of freedom.
    };

    //! Entity id, unique in the world.
    std::string id;
    //! Role of the entity.
    Type type = Type::Prop;
    //! Type of the entity for the planner (a type of the PDDL domain), or
    //! empty: the planner does not see it.
    std::string kind;
    //! Words a person uses for it ("the red cube", "red one"), given to a
    //! language model with the beliefs; empty: its id only.
    std::vector<std::string> words;
    //! Asset id or path, as written.
    std::string model_ref;
    //! Robot model file; empty for a shape created directly.
    std::filesystem::path model;
    //! Folder of the model in its package: the files beside it (a learned
    //! policy). @ref model may be a copy with absolute mesh paths, elsewhere.
    std::filesystem::path model_folder;
    //! Primitive geometry, when there is no model.
    std::optional<ShapeDesc> shape;
    //! World pose; ignored when @ref attach is set.
    Pose pose{ Vector3::ZERO, Quaternion{} };
    //! Where it hangs from, or nothing (placed by @ref pose).
    std::optional<Attachment> attach;
    //! How the physics backend treats it.
    Physics physics = Physics::None;
    //! Mass of a primitive body (kg).
    Mass mass{ 1.0 };
    //! Sliding friction. A negative value keeps the value from the model file.
    double friction = -1.0;
    //! Uniform offsets [min, max] per axis (m), drawn at each reset.
    std::array<std::array<double, 2>, 3> randomize{};

    // --- Robot and tool
    // -------------------------------------------------------
    //! Joint positions held at reset (robot).
    JointPosture home;
    //! Acceleration and jerk of joints, from the @c joints: section (robot).
    JointRateLimits joint_rates;
    //! Sensors carried.
    std::vector<SensorDesc> sensors;
    //! Actuators carried.
    std::vector<ActuatorDesc> actuators;
    //! Entities a tool works on (a drill on its workpiece): its contacts
    //! with them are not collisions.
    std::vector<std::string> touches;

    // --- Actor
    // ---------------------------------------------------------------
    //! How an actor looks and moves (type actor only).
    ActorDesc actor;
};

// ****************************************************************************
//! What physically exists at the start of a run: robots, tools, bodies and
//! props, where they are and what they hang from.
//!
//! Read from a world file by @c loadWorld (Package layer), or built in C++.
//!
//! @code
//! robotik::CellDesc world;
//! world.entities.push_back({ .id = "arm", .type = robotik::EntityDesc::Type::Robot,
//!                            .model = "arm.urdf" });
//! robotik::EntityDesc const& robot = robotik::onlyRobot(world);
//! (void)robotik::mountTool(world, "gripper");  // swap the tool of the robot
//! @endcode
// ****************************************************************************
struct PhysicsSpec
{
    // ------------------------------------------------------------------------
    //! What simulates the world (@c backend:).
    // ------------------------------------------------------------------------
    enum class Backend : std::uint8_t
    {
        Mujoco,   //!< MuJoCo, in the process.
        External, //!< Another simulator: see @ref ExternalWorld.
    };

    //! What simulates the world.
    Backend backend = Backend::Mujoco;
    //! Metrics that the other simulator sends (@c metrics:), for an
    //! external backend: the conditions may read them, 0 until sent.
    std::vector<std::string> external_metrics;
    //! Queries that the other simulator answers (@c queries:), for an
    //! external backend, such as @c skill_succeeded when it runs the skills:
    //! they replace the queries of RobotIK of the same name, 0 until sent.
    std::vector<std::string> external_queries;
    //! Level of everything not in @ref overrides.
    PhysicsFidelity fidelity = PhysicsFidelity::Abstract;
    //! Level per world entity or actuator id.
    std::map<std::string, PhysicsFidelity, std::less<>> overrides;
    //! How the mobile bases move (@c locomotion:); empty: the default,
    //! @ref LocomotionFidelity::Kinematic (see @ref locomotionOf).
    std::optional<LocomotionFidelity> locomotion;
};

// -------------------------------------------------------------------------
//! @return How the mobile bases of a world with @p p_physics move.
// -------------------------------------------------------------------------
[[nodiscard]] inline LocomotionFidelity
locomotionOf(PhysicsSpec const& p_physics)
{
    return p_physics.locomotion.value_or(LocomotionFidelity::Kinematic);
}

// -------------------------------------------------------------------------
//! @param p_id Entity or actuator id.
//! @return Its level.
// -------------------------------------------------------------------------
[[nodiscard]] inline PhysicsFidelity fidelityOf(PhysicsSpec const& p_physics,
                                                std::string_view p_id)
{
    auto const found = p_physics.overrides.find(p_id);
    return found == p_physics.overrides.end() ? p_physics.fidelity
                                              : found->second;
}

// -------------------------------------------------------------------------
//! @param p_a Id of one side.
//! @param p_b Id of the other side.
//! @return Level of an interaction: the most detailed of its two sides.
// -------------------------------------------------------------------------
[[nodiscard]] inline PhysicsFidelity
fidelityBetween(PhysicsSpec const& p_physics,
                std::string_view p_a,
                std::string_view p_b)
{
    return std::max(fidelityOf(p_physics, p_a), fidelityOf(p_physics, p_b));
}


// ****************************************************************************
//! Everything a @ref RoboticCell is built from.
//!
//! @code
//! robotik::RoboticCellDescription cell;
//! cell.id = "demo";
//! cell.world.entities.push_back({ .id = "arm", .type = robotik::EntityDesc::Type::Robot,
//!                                 .model = "arm.urdf" });
//! cell.controller.behavior_tree = "pick.bt.yaml";
//! cell.faults.push_back({ Seconds(3.0), "camera", true });
//! @endcode
// ****************************************************************************
struct CellDesc
{
    //! World id.
    std::string id;
    //! A floor plane is built.
    bool floor = false;
    //! Sliding friction of the floor.
    double floor_friction = 1.0;
    //! Every entity, in file order.
    std::vector<EntityDesc> entities;
    //! Sensors fixed to the cell, not to a robot (world file @c cell:): a
    //! camera above the table. Their @c parent is empty: the pose of a
    //! camera is in the world frame. Camera, range scanner, microphone.
    std::vector<SensorDesc> sensors;
    //! Actuators fixed to the cell (a speaker); a plugin adds its own in C++
    //! (@c RoboticCell::getDevices).
    std::vector<ActuatorDesc> actuators;
    //! Physics fidelity of the entities (the scenario chooses it).
    PhysicsSpec physics;
    //! Packs the models were resolved with; scenario logics resolve their own
    //! models with it.
    AssetResolver assets;
};

// ----------------------------------------------------------------------------
//! @param p_world World to search.
//! @param p_id Entity id.
//! @return The entity, or null.
// ----------------------------------------------------------------------------
[[nodiscard]] EntityDesc const* findEntity(CellDesc const& p_world,
                                           std::string_view p_id);

// ----------------------------------------------------------------------------
//! The robot of a world that has one. A world with several robots has no
//! implicit one: walk @ref robotsOf or find one by id (@ref findEntity).
//! @param p_world A world with one robot.
//! @return The robot entity.
//! @throws std::logic_error when the world has several robots.
// ----------------------------------------------------------------------------
[[nodiscard]] EntityDesc const& onlyRobot(CellDesc const& p_world);

// ----------------------------------------------------------------------------
//! @param p_world World to search.
//! @return Every robot entity, in file order.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<EntityDesc const*> robotsOf(CellDesc const& p_world);

// ----------------------------------------------------------------------------
//! @param p_world World to search.
//! @param p_robot Robot id; empty for the only robot (throws
//!   std::logic_error when there are several).
//! @return Tool attached to the flange of that robot, or null.
// ----------------------------------------------------------------------------
[[nodiscard]] EntityDesc const* mountedTool(CellDesc const& p_world,
                                            std::string_view p_robot = {});

// ----------------------------------------------------------------------------
//! Describe the mounted tool for the robot runtime and physics. Read its robot
//! model file and attachment links from @c attach. The @c parent is the robot
//! flange; @c frame is the tool mounting frame. Missing link names use the @ref
//! ToolMount defaults.
//! @param p_world World to search.
//! @param p_robot Robot id; empty for the only robot (throws
//!   std::logic_error when there are several).
//! @return The mount, without URDF when the robot has no tool.
// ----------------------------------------------------------------------------
[[nodiscard]] ToolMount toolMountOf(CellDesc const& p_world,
                                    std::string_view p_robot = {});

// ----------------------------------------------------------------------------
//! Tells whether a shaped prop is handled by the physics engine: a prop
//! with rigid physics, a box that a rigid gripper can take, or a container
//! that can receive rigid objects. It reads the description only. See
//! doc/reference/04-scenario-file.md, "Physics fidelity".
//! @param p_world World of the prop.
//! @param p_prop An entity of @p p_world.
//! @return False for anything else than a prop with a shape.
// ----------------------------------------------------------------------------
[[nodiscard]] bool isRigidProp(CellDesc const& p_world,
                               EntityDesc const& p_prop);

// ----------------------------------------------------------------------------
//! Changes the tool of a robot. The previous tool of that robot goes back to
//! storage.
//! @param p_world World to change.
//! @param p_id Tool id; empty removes the tool.
//! @param p_robot Robot id; empty for the only robot.
//! @return Fails for an unknown tool or robot, or an empty @p p_robot in a
//!   world with several robots.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> mountTool(CellDesc& p_world,
                                     std::string_view p_id,
                                     std::string_view p_robot = {});

// ----------------------------------------------------------------------------
//! @return True when a robot of @p p_world has a mobile base actuator
//!   (@c type: @c mobile_base): @c physics.locomotion then applies.
// ----------------------------------------------------------------------------
[[nodiscard]] bool hasMobileBase(CellDesc const& p_world);

// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> validate(CellDesc const& p_world);

// ----------------------------------------------------------------------------
//! Checks the physics section of a scenario against its world: a level of
//! locomotion needs a mobile base, another simulator chooses its own, and
//! a base moved outside MuJoCo (ideal, kinematic) shares the world with no
//! physical body. Call it once the scenario has set @ref CellDesc::physics.
//! @param p_world The world with the physics of its scenario.
//! @return Fails with the first broken rule.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> validatePhysics(CellDesc const& p_world);

// ----------------------------------------------------------------------------
//! Checks the world (see @ref validate(CellDesc const&)) and that
//! every physics override names an entity or an actuator of it.
//! @param p_description The cell to check.
//! @return Fails with the first broken rule.
} // namespace robotik
