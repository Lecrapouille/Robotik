// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MujocoBackend.hpp
//! Connects robots to the MuJoCo physics engine, which calculates how their
//! bodies move and make contact.
//!
//! Each loaded robot model becomes its own connected group of bodies in the
//! shared MuJoCo world. Robots and objects can therefore make contact.
//!
//! Why one shared world: two arms that pass a part, or a robot that pushes a
//! box, must touch each other. Separate physics per robot could not compute
//! these contacts. The cell advances the world once per period, in substeps
//! of @ref robotik::MujocoOptions::timestep (1 ms by default), after every
//! robot has written its commands (doc/architecture/07-backends.md).
//!
//! @par Contract
//! - Promises: one physics for every robot and body of a world; contacts,
//!   welds and wrenches come from MuJoCo.
//! - Expects: chains are loaded before the first step; names are unique.
//! - Errors: a URDF that MuJoCo cannot read, or an unknown chain or link,
//!   throws @c std::runtime_error when the cell is built.
//! - Limits: simulation only (librobotik-simulation). On a real robot a
//!   driver takes the place of this backend.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Hal/PhysicsWorld.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Hal/ToolMount.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! How the robot is placed in the MuJoCo world.
//!
//! @code
//! robotik::MujocoOptions options;
//! options.floating_base = true;            // a walking robot
//! options.floor = true;
//! options.friction["caster_link"] = 0.05;  // a ball that slides
//! options.armature["hip_joint"] = 0.01;    // rotor inertia of a servo
//! @endcode
// ****************************************************************************
struct MujocoOptions
{
    //! Free joint on the root link (mobile robots); false bolts the root
    //! link at the base pose of the robot.
    bool floating_base = false;
    //! Infinite ground plane at z = 0.
    bool floor = false;
    //! Sliding friction per link name (default 1): e.g. a caster ball.
    std::unordered_map<std::string, double> friction;
    //! Sliding friction of the ground plane when @ref floor is set.
    double floor_friction = 1.0;
    //! Physics step; the joint loops run at this rate.
    Seconds timestep{ 0.001 };
    //! Gives the joint loops the gravity and Coriolis effort (@c qfrc_bias,
    //! @ref RobotIo::measureBias) of the actuated joints: they add it to
    //! their effort, within its limit, as an industrial drive does. A legged robot runs by a learned policy
    //! turns it off: the policy was trained without it.
    bool gravity_compensation = true;
    //! Extra resistance to acceleration from each motor rotor, in kg.m².
    //! Calculate it as rotor inertia times gear ratio squared. URDF cannot
    //! store it. Raise values below the default minimum unless @ref
    //! exact_inertia is enabled.
    std::unordered_map<std::string, double> armature;
    //! Resistance to joint speed (N·m·s/rad), by joint name. Used only when
    //! @ref exact_inertia is enabled.
    std::unordered_map<std::string, double> damping;
    //! Joints listed in @ref armature or @ref damping keep these values, even
    //! below the usual minimum. This supports small motors. Other joints keep
    //! the default minimum, which compensates for missing motor inertia in the
    //! model file.
    bool exact_inertia = false;
};

// ****************************************************************************
//! Placement settings for one loaded robot or object model.
//!
//! @code
//! robotik::ChainOptions box;
//! box.floating = true;
//! box.pose.position = robotik::Vector3(0.5, 0.0, 0.1);
//! box.prefix = "box_";
//! std::string const chain = physics.load("box.urdf", box);
//! @endcode
// ****************************************************************************
struct ChainOptions
{
    //! Free joint on the chain root. The robot chain stays fixed unless
    //! @ref MujocoOptions::floating_base is set.
    bool floating = false;
    //! Starting position and direction of the model root, with Z pointing up. A
    //! fixed model stays attached there. The first model ignores this setting
    //! and follows the robot base.
    Pose pose{ Vector3::ZERO, Quaternion{} };
    //! Sliding friction for all shapes in the model. A negative value keeps the
    //! value from the model file.
    double friction = -1.0;
    //! Put before every MuJoCo name of the chain (bodies, joints, geoms,
    //! meshes), so two copies of a model can share the world. The robot and
    //! its tool use the same prefix; RobotIK names stay local (see
    //! @ref MujocoBackend::join). Ignored for the first chain.
    std::string prefix;
    //! Mecanum or omni wheels of a mobile base, to roll on the floor. See
    //! @ref Rollers.
    struct Rollers
    {
        //! The wheels: position, rim speed shares and rolling radius. The
        //! shares give the angle of the rollers (45 degrees for Mecanum,
        //! 90 degrees for omni).
        WheelLayout layout;
        //! The wheel joint of each wheel of @ref layout, in the same order.
        std::vector<std::string> joints;
        //! Links that slide on the floor (a ball caster): their shapes get a
        //! friction of 0.01 that wins over the friction of the floor.
        std::vector<std::string> casters;
        //! Rollers around each wheel. Eight keep the height of the base
        //! within 1 mm while it rolls.
        int count = 8;
    };
    //! Adds passive rollers around the listed wheels: free rolling bodies that
    //! alone touch the floor, so the base moves by friction as a real Mecanum
    //! or omni base. The wheel joints stay the only joints RobotIK sees:
    //! Pinocchio and the joint arrays never see the rollers. Each wheel joint
    //! must be where @ref Rollers::layout puts its wheel, and turn the way it
    //! says, or @ref MujocoBackend::compile throws. The base needs a free
    //! joint and the world a floor.
    std::optional<Rollers> rollers;
};

// ****************************************************************************
//! A free box created directly, without a robot model file. Its origin is its
//! centre.
//!
//! @code
//! robotik::FreeBox cube;
//! cube.name = "red_cube";
//! cube.size = robotik::Vector3(0.04, 0.04, 0.04);
//! cube.mass = 0.05;
//! cube.pose.position = robotik::Vector3(0.4, 0.2, 0.02);
//! physics.addBox(cube);
//! @endcode
// ****************************************************************************
struct FreeBox
{
    //! Body name in MuJoCo, also the world entity id.
    std::string name;
    //! Full extents (m) along the box axes.
    Vector3 size = Vector3::ZERO;
    //! Mass (kg).
    double mass = 1.0;
    //! Diagonal inertia (kg·m²) at the centre, in the box frame.
    Vector3kgm2 inertia = Vector3kgm2::ZERO;
    //! Start pose in the world frame.
    Pose pose{ Vector3::ZERO, Quaternion{} };
    //! Sliding friction.
    double friction = 1.0;
    //! True: a static body (a wall), false: a free body.
    bool fixed = false;
};

// ****************************************************************************
//! Time-stepping physics backend built on MuJoCo.
//!
//! This driver connects RobotIK to the MuJoCo physics engine. @ref RobotRuntime
//! owns it. A separate @ref Kinematics object calculates robot geometry. Skills
//! send commands through Robot; they cannot access the driver directly.
//!
//! MuJoCo calculates body movement, motors and contacts. This class keeps its
//! @c mjModel settings and @c mjData state private. It matches RobotIK joint
//! names to MuJoCo numbers. If a robot file lacks mass or inertia, a temporary
//! copy receives defaults. The original model stays unchanged for Pinocchio and
//! Compages. @ref load adds separate connected models. @ref attach joins one
//! model to another; @ref detach returns it to the world. The combined
//! description receives the floor, friction and free-joint settings before
//! compilation. Each parallel environment owns a separate instance.
//!
//! @par MuJoCo positions, speeds and forces
//! @li @b qpos stores joint positions in @c mjData.qpos. A turning joint uses
//! one angle; a sliding joint uses one distance. A free base uses seven values:
//! x, y, z and four rotation values (w, x, y, z), called a quaternion.
//! @li @b qvel stores speeds in @c mjData.qvel. A turning or sliding joint uses
//! one value. A free base uses six: three movement speeds in world coordinates
//! and three turning speeds in body coordinates.
//! @li @b DOF means one independent movement direction, or degree of freedom.
//! There are @c model.nv speed directions. Forces and torques act on these
//! directions through @c qfrc_applied. A one-direction joint shares its speed
//! and DOF index. Free and ball joints do not use the same positions and speed
//! layout.
//! @li @c qfrc_applied stores external forces and torques added at each step.
//! It holds the motor efforts from @ref JointSet::control, which include
//! the gravity compensation (@c qfrc_bias given to the loops), unless @ref
//! MujocoOptions::gravity_compensation is disabled.
//! @li @c ctrl stores commands for joints connected to MuJoCo actuators by
//! the robot model. These joints get the effort of their loop without the
//! compensation, divided by the gear of the actuator; the compensation
//! stays in @c qfrc_applied, outside the control range of the actuator.
//! @li @c mj_forward recalculates geometry and forces from @b qpos and
//! @b qvel without advancing time. @ref reset uses it.
//! @li @c cfrc_int stores the force and torque between a body and its parent.
//! @ref wrench reads it after @c mj_rnePostConstraint.
//!
//! @code
//! auto physics = std::make_unique<robotik::MujocoBackend>(
//!     robotik::MujocoOptions{ .floating_base = true, .floor = true });
//! std::string const arm = physics->load("robot_6axis.urdf");
//! std::string const tool = physics->load("tool_gripper.urdf");
//! physics->attach(arm, "flange", tool, "tool_mount");
//! robot.connect(std::move(physics));
//! @endcode
// ****************************************************************************
class MujocoBackend final: public RobotBackend, public PhysicsWorld
{
    //! One robot bound to the physics, with its MuJoCo indices.
    struct Member;

public:

    // -------------------------------------------------------------------------
    //! @param p_options Placement, floor, friction, timestep, inertia.
    // -------------------------------------------------------------------------
    explicit MujocoBackend(MujocoOptions p_options = {});
    ~MujocoBackend() override;

    // -------------------------------------------------------------------------
    //! Makes a backend for one robot of a world of several robots. Connect
    //! one per robot (@ref RobotRuntime::connect); the cell calls
    //! @ref advance once for them all.
    //!
    //! @code
    //! auto physics = std::make_shared<robotik::MujocoBackend>();
    //! (void)physics->load("left.urdf", { .prefix = "left_" });
    //! (void)physics->load("right.urdf", { .prefix = "right_" });
    //! left.connect(robotik::MujocoBackend::member(physics, "left_"));
    //! right.connect(robotik::MujocoBackend::member(physics, "right_"));
    //! @endcode
    //!
    //! @param p_physics Physics shared by every robot of the world.
    //! @param p_prefix Chain prefix of the robot.
    //! @return The backend to connect.
    // -------------------------------------------------------------------------
    [[nodiscard]] static std::unique_ptr<RobotBackend>
    member(std::shared_ptr<MujocoBackend> p_physics, std::string p_prefix);

    // -------------------------------------------------------------------------
    //! Loads one URDF as its own kinematic chain.
    //! @param p_urdf URDF file.
    //! @param p_options Placement, friction and name prefix of the chain.
    //! @return The chain name (the URDF @c robot name, made unique if needed).
    //! @throws std::runtime_error if MuJoCo cannot parse the file.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string load(std::filesystem::path const& p_urdf,
                                   ChainOptions const& p_options = {});

    // -------------------------------------------------------------------------
    //! Loads a robot and the tool mounted on it, the tool with the same
    //! name prefix, its mount link on the flange link of the robot. The one
    //! way RobotIK puts a robot in MuJoCo: @c StandaloneRobot::open and
    //! @c RoboticCell both call it, with the same @ref ToolMount as the
    //! @ref RobotRuntime of the robot.
    //! @param p_urdf URDF file of the robot.
    //! @param p_tool Tool mounted on it, or none.
    //! @param p_options Placement, friction and name prefix of the robot.
    //! @return The chain name of the robot.
    //! @throws std::runtime_error if a file or a link is missing.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string loadRobot(std::filesystem::path const& p_urdf,
                                        ToolMount const& p_tool,
                                        ChainOptions const& p_options = {});

    // -------------------------------------------------------------------------
    //! Maps the joints of a robot to MuJoCo @b qpos, @b DOF and actuator
    //! indices: the robot of the first chain (@ref join with no prefix).
    //! @param p_robot Robot of the first chain.
    // -------------------------------------------------------------------------
    void attach(RobotIo& p_robot) override;

    // -------------------------------------------------------------------------
    //! Resets @c mjData, writes the joint positions and the base pose of
    //! every bound robot, then runs @c mj_forward.
    //! @param p_robot Robot asking for the reset.
    // -------------------------------------------------------------------------
    void reset(RobotIo& p_robot) override;

    // -------------------------------------------------------------------------
    //! Does nothing: the joint loops read the commands of the robots in each
    //! substep of @ref advance.
    // -------------------------------------------------------------------------
    void write(RobotIo& p_robot, Seconds p_dt) noexcept override;

    // -------------------------------------------------------------------------
    //! Measures the free base of @p p_robot, if it has one. Its joints were
    //! measured in each substep of @ref advance.
    //! @param p_robot A robot bound to this world.
    // -------------------------------------------------------------------------
    void read(RobotIo& p_robot) noexcept override;

    // -------------------------------------------------------------------------
    //! Integrates @p_dt in steps of @ref MujocoOptions::timestep, once for
    //! the whole world. Each physics step runs the joint loops of every bound
    //! robot, applies their efforts with gravity compensation, then measures
    //! the joints.
    //! @param p_dt Duration to integrate.
    //! @throws std::invalid_argument for a @p p_dt not positive and finite.
    // -------------------------------------------------------------------------
    void advance(Seconds p_dt) noexcept override;

    // -------------------------------------------------------------------------
    //! @return The time of the MuJoCo data (sum of the physics timesteps).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Seconds> time() const noexcept override;

    // -------------------------------------------------------------------------
    //! Binds one more robot of the world. Its joint @c j is the MuJoCo
    //! joint @c p_prefix + j. Binding the same robot again replaces its
    //! binding.
    //! @param p_robot Robot to bind.
    //! @param p_prefix @ref ChainOptions::prefix its chain was loaded with
    //!   (empty: the first chain).
    //! @throws std::runtime_error if no chain was loaded with @p_prefix.
    // -------------------------------------------------------------------------
    void join(RobotIo& p_robot, std::string const& p_prefix);

    // -------------------------------------------------------------------------
    //! Adds a free box compiled with the chains. The origin is the centre.
    //! Call it before the backend is attached to a robot.
    //! @param p_box Name, size, mass and pose of the box.
    // -------------------------------------------------------------------------
    void addBox(FreeBox const& p_box);

    // -------------------------------------------------------------------------
    //! Declares a weld between two bodies, off, compiled with the chains:
    //! @ref weld turns it on. The two bodies never collide with each other.
    //! Call it before the backend is attached to a robot.
    //! @param p_name Weld name, given to @ref weld.
    //! @param p_body1 Body that holds.
    //! @param p_body2 Body that is held.
    // -------------------------------------------------------------------------
    void addWeld(std::string p_name, std::string p_body1, std::string p_body2);

    // -------------------------------------------------------------------------
    //! Makes two bodies never collide with each other. Call it before the
    //! backend is attached to a robot.
    //! @param p_body1 First body.
    //! @param p_body2 Second body.
    // -------------------------------------------------------------------------
    void excludeContacts(std::string p_body1, std::string p_body2);

    // -------------------------------------------------------------------------
    //! Hangs @p_robot2 on @p_robot1 (a tool on an arm).
    //!
    //! @p_joint1 and @p_joint2 name a link, or a joint (the link that joint
    //! moves). The named link of @p_robot2 and every body under it become
    //! children of the named link of @p_robot1. The chain can be separated
    //! again with @ref detach.
    //! @param p_robot1 Chain that carries.
    //! @param p_joint1 Link or joint of @p_robot1 (e.g. @c flange).
    //! @param p_robot2 Chain that is carried.
    //! @param p_joint2 Link or joint of @p_robot2 (e.g. @c tool_mount);
    //!   empty for its root link.
    //! @param p_offset Pose of the link of @p_robot2 in the link of
    //!   @p_robot1 (an arm 0.12 m above the deck of a base).
    //! @throws std::runtime_error if a chain or a link is unknown, or if
    //!   @p_robot2 is already attached.
    // -------------------------------------------------------------------------
    void attach(std::string const& p_robot1,
                std::string const& p_joint1,
                std::string const& p_robot2,
                std::string const& p_joint2,
                Pose const& p_offset = Pose{ Vector3::ZERO, Quaternion{} });

    // -------------------------------------------------------------------------
    //! Undoes @ref attach. @p_robot2 is a chain of its own again, standing
    //! in the world. The arguments are those given to @ref attach.
    //! @param p_robot1 Chain that carried.
    //! @param p_joint1 Link or joint of @p_robot1.
    //! @param p_robot2 Chain that was carried.
    //! @param p_joint2 Link or joint of @p_robot2.
    // -------------------------------------------------------------------------
    void detach(std::string const& p_robot1,
                std::string const& p_joint1,
                std::string const& p_robot2,
                std::string const& p_joint2);

    // -------------------------------------------------------------------------
    //! Turns a weld of @ref addWeld on or off (see @ref PhysicsWorld::weld).
    // -------------------------------------------------------------------------
    bool weld(std::string const& p_name, bool p_on) override;

    // -------------------------------------------------------------------------
    //! Moves a free body at rest (see @ref PhysicsWorld::placeBody).
    // -------------------------------------------------------------------------
    bool placeBody(std::string const& p_body, Pose const& p_pose) override;

    // -------------------------------------------------------------------------
    //! Casts a ray with @c mj_ray against every geom except the robot ones
    //! (see @ref PhysicsWorld::raycast).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length> raycast(Vector3 const& p_origin,
                                                Vector3 const& p_direction,
                                                Length p_max) const noexcept override;

    // -------------------------------------------------------------------------
    //! Same as @ref raycast, ignoring the robot of chain prefix @p_prefix
    //! (the robot carrying the sensor) instead of the first one.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Length>
    raycast(Vector3 const& p_origin,
            Vector3 const& p_direction,
            Length p_max,
            std::string const& p_prefix) const;

    // -------------------------------------------------------------------------
    //! Reads @c cfrc_int of the body of a link, moved to the link origin
    //! and expressed in the link frame.
    //! @param p_link Link name.
    //! @return The wrench, or nothing for an unknown link.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Wrench>
    wrench(std::string const& p_link) const noexcept override;

    // -------------------------------------------------------------------------
    //! @param p_body Body name.
    //! @return World pose of the body after the last step or reset, or
    //!   nothing when unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<Pose>
    bodyPose(std::string const& p_body) const noexcept override;

    // -------------------------------------------------------------------------
    //! @return @c mjData.contact with the names of the bodies of both geoms.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Contact> contactList() const override;

    // -------------------------------------------------------------------------
    //! @return Active contacts after the last step (@c mjData.ncon), robot
    //!   against the floor excluded.
    // -------------------------------------------------------------------------
    [[nodiscard]] int contacts() const noexcept override;

private:

    //! Drops the compiled model: the spec changed.
    void invalidate();
    //! Compiles the spec into a model and its data.
    void compile();
    //! Maps the joints of a member to MuJoCo indices.
    void bind(Member& p_member);

private:

    //! MuJoCo settings, model, state and name tables, kept private to this
    //! implementation.
    struct Impl;
    //! Heap-allocated implementation.
    std::unique_ptr<Impl> m_impl;
    //! Options given at construction.
    MujocoOptions m_options;
};

} // namespace robotik
