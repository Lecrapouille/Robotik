// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedCell.hpp
//! Runs the robots and objects in one work area, with shared physics. It stores
//! their actual positions. A Mission adds the decisions and work for the
//! robots. The part that also exists on real robots (robots, resources,
//! devices, clock, order of a step) is @ref robotik::RoboticCell, its base.
//!
//! A *cell* is the place where robots work, as in a factory (see
//! doc/reference/glossary.md). This class is the physical part only: what
//! exists, how it moves, where it really is. What the robots must do (a
//! controller, skills, beliefs, faults) is a @ref robotik::Mission, one
//! layer above; the skills never see this class.
//!
//! @par Contract
//! - Promises: same description and same seed, same world. The truth
//!   (@ref robotik::SimulatedCell::requirePose,
//!   @ref robotik::SimulatedCell::requireQuery, @ref robotik::SimulatedCell::held)
//!   is for metrics, assertions and RL rewards; @c make @c check-layers
//!   compiles the skills and the planner without this header.
//! - Expects: @ref robotik::SimulatedCell::activate once, then one
//!   @ref robotik::SimulatedCell::step per control period.
//! - Errors: a description that cannot be built throws @c std::runtime_error
//!   in the constructor; a name written in C++ that the world does not have
//!   throws @c std::invalid_argument (methods that start with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Common/Result.hpp"

#include "RobotIK/Simulation/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace compages::world
{
class World;
}

namespace robotik
{

class GraspModel;  // Simulation/Cell/Grasp/GraspModel.hpp, private to the core
class HeldObjects; // Simulation/Cell/Grasp/GraspModel.hpp, private to the core
class Kinematics;

namespace ecs
{
struct Shape;
}

// ****************************************************************************
//! Robots and objects in one world, with one physics, replayable from a
//! seed.
//!
//! A cell is a @ref RoboticCell (the robots, their resources, the devices of
//! the cell, the clock, the order of a step) with a simulated world on top:
//! objects, a floor, the shared physics, the 3D scene, what the grippers
//! hold and the truth for result measurements. It does not choose the robot
//! work. A @ref Mission makes those decisions.
//!
//! When: a mission builds one; a program that only wants robots and
//! objects moving in a physics, without a job, uses it alone. A program on
//! real robots uses a @ref RoboticCell.
//!
//! The constructor creates robots, devices and world objects from the
//! description. Call @ref activate after the scenario logic selects its physics
//! settings or driver: it builds the physics once for all the robots. Each
//! step runs the control cycle of RoboticCell, with the world between its parts: the
//! bodies follow the physics before the sensors read them, then the grasps
//! and the contacts.
//!
//! Guarantees: the same description and the same seed give the same world.
//! Limits: no controller, no skill, no belief here (see @ref Mission).
//!
//! @code
//! robotik::SimulatedCell cell(world, std::move(desc));
//! robotik::require(cell.activate());
//! cell.reset(robotik::Seed{ 1 });
//! cell.step(robotik::Seconds(0.01));
//! double const x = cell.requirePose("cube").position.x;   // truth
//! @endcode
// ****************************************************************************
class SimulatedCell final: public RoboticCell
{
public:

    // -------------------------------------------------------------------------
    //! Builds a cell, its world and its physics, headless, then starts the
    //! first episode.
    //! @param p_desc Robots, objects, physics fidelity.
    //! @param p_seed Seed of the first episode (layout of the objects, noise
    //!   of the sensors).
    //! @return The cell, or why it could not be built.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<SimulatedCell>> open(CellDesc p_desc,
                                                     Seed p_seed = Seed{ 0U });

    //! Advance the cell for a fixed duration.
    void run(Seconds p_duration, Seconds p_dt = Seconds(0.01))
    {
        for (std::size_t left = countSteps(p_duration, p_dt); left > 0U; --left)
        {
            step(p_dt);
        }
    }

    // -------------------------------------------------------------------------
    //! Builds the robots, their devices and the entities of the description.
    //! The physics is built later by @ref activate.
    //! @param p_world ECS world receiving the entities; it must outlive the
    //!   cell.
    //! @param p_desc What to build: robots, objects, physics fidelity.
    //! @throws std::runtime_error when the description breaks a rule of
    //!   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    SimulatedCell(compages::world::World& p_world, CellDesc p_desc);
    ~SimulatedCell();

    // -------------------------------------------------------------------------
    //! Builds the shared physics and gives it to every robot, puts the robots
    //! at their home position, then starts them (@ref RoboticCell::activate).
    //! Call it once the devices are added, and before the first step: a step
    //! of a cell that is not active moves nothing. A backend that the scenario
    //! logic connected itself is kept: no physics is then built. After
    //! @ref deactivate, a second call starts the same physics again.
    //!
    //! At @c physics.locomotion @c ideal or @c kinematic, a robot with a
    //! mobile base actuator already has its backend: the constructor
    //! plugged a @ref KinematicBase. Such a base moves outside the physics,
    //! so the other robots need a backend from the scenario logic, or the cell
    //! does not start. At @c dynamic, MuJoCo moves the base with the other
    //! robots: a free joint, a floor and rollers on its wheels
    //! (@ref ChainOptions::rollers).
    //!
    //! @ref open calls it.
    //! @return Why the physics could not be built or a robot did not start.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> activate() override;

    // -------------------------------------------------------------------------
    //! Lists in the feed (@ref feed) each camera that has no source of
    //! its own: a camera of the simulated world, which waits for the
    //! pictures of a view. A camera whose source a scenario logic gave in its
    //! setup (a real USB camera, a procedural picture) is not listed. Call it
    //! after that setup; @ref Simulation calls it when a perception
    //! level is @c sensed, and only then.
    // -------------------------------------------------------------------------
    void feedCameras();

    // -------------------------------------------------------------------------
    //! Paints a picture on the ground, centered on the world origin (a track
    //! to follow, a map): a view draws it instead of its floor grid. Data in
    //! the world (@ref ecs::GroundPicture): headless, nothing reads it.
    //! @param p_image RGB image; row 0 is the +Y edge.
    //! @param p_width Extent along the world X axis.
    //! @param p_height Extent along the world Y axis.
    // -------------------------------------------------------------------------
    void paintGround(Image p_image, Length p_width, Length p_height);

    // -------------------------------------------------------------------------
    //! Opens a sheet to paint on, on the +X face of @p p_entity
    //! (@ref ecs::Canvas). Opened again, it is emptied.
    //! @param p_width Y extent of the entity.
    //! @param p_height Z extent of the entity.
    // -------------------------------------------------------------------------
    void openCanvas(compages::world::Entity p_entity, Length p_width, Length p_height);

    // -------------------------------------------------------------------------
    //! Puts a dot of ink on the sheet of @p p_entity (@ref openCanvas); does
    //! nothing on an entity without a sheet. The dots are kept: a view
    //! attached later draws them all.
    //! @param p_y Distance from the origin of the entity along its Y axis.
    //! @param p_z Distance from the origin of the entity along its Z axis.
    //! @param p_color Red, green, blue in [0, 1].
    // -------------------------------------------------------------------------
    void ink(compages::world::Entity p_entity,
             Length p_y,
             Length p_z,
             std::array<float, 3> const& p_color);

    // -------------------------------------------------------------------------
    //! Advances the world by one step: the step of the cell (@ref
    //! RoboticCell::step), with the world between its parts: the bodies follow
    //! the physics before the sensors read them, then the grasps and the
    //! contacts.
    //! @param p_dt Duration of the step.
    //! @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt) override;

    // -------------------------------------------------------------------------
    //! Starts a new episode: robots at home, sensors seeded, props and
    //! actors placed (where another simulator puts them, see @ref external,
    //! else shifted by the seed when the description asks), the clock at
    //! zero.
    //! @param p_seed Derives the layout ("world") and the sensor noise (one
    //!   stream per sensor name).
    // -------------------------------------------------------------------------
    void reset(Seed p_seed);

    // -------------------------------------------------------------------------
    //! @param p_runtime A robot of this cell, or its devices.
    //! @return The entities that draw it (root, links, sensor readings).
    //! @throws std::logic_error if @p p_runtime is not of this cell.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotScene& scene(RobotRuntime const& p_runtime);

    //! @copydoc scene(RobotRuntime const&)
    [[nodiscard]] RobotScene const&
    scene(RobotRuntime const& p_runtime) const;

    // --- Ground truth: for metrics, assertions, RL rewards; never for skills -

    // -------------------------------------------------------------------------
    //! True pose of an entity or one of its frames.
    //!
    //! @code
    //! double const x = cell.requirePose("cube").position.x;
    //! robotik::Pose const tcp = cell.requirePose("arm.tcp");
    //! @endcode
    //!
    //! @param p_reference @c entity or @c entity.frame: a robot link, a link
    //!   of a body model, or the origin of a prop or a primitive body.
    //! @return The pose in the world frame.
    //! @throws std::invalid_argument for an unknown entity or frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requirePose(std::string_view p_reference) const;

    // -------------------------------------------------------------------------
    //! Read a named measurement of the actual world. Built-in queries include
    //! @c distance, @c inside, @c on, @c touching and @c collision_count. Other
    //! queries are @c pose_error, @c orientation_error, @c tool_is_attached,
    //! @c joint_limits_respected, @c holding and @c base_error.
    //! @ref addQuery can add project queries.
    //!
    //! @code
    //! bool const done = cell.requireQuery("inside", { "red_cube", "box" }) == 1.0;
    //! @endcode
    //!
    //! @param p_name Query name.
    //! @param p_args Its arguments.
    //! @return The answer; nothing when it has no value now.
    //! @throws std::invalid_argument for an unknown query, a wrong number of
    //!   arguments or an unknown entity.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<double>
    requireQuery(std::string_view p_name,
                 std::vector<std::string> const& p_args) const;

    // -------------------------------------------------------------------------
    //! Truth: the entity a gripper holds. A skill only knows that the cup
    //! holds something (@c VacuumGripper::isHolding) and what it says it took
    //! (@c VacuumGripper::label).
    //! @param p_gripper A gripper of a robot of the cell.
    //! @return The entity held, or an invalid id.
    // -------------------------------------------------------------------------
    [[nodiscard]] compages::world::EntityId
    held(VacuumGripper const& p_gripper) const;

    // -------------------------------------------------------------------------
    //! Adds a world query that conditions may use, e.g. a measure only a
    //! plugin knows. Call it in @ref ScenarioLogic::setup, before the
    //! scenario conditions are read.
    //!
    //! @code
    //! p_mission.cell().addQuery({ .name = "height", .min_args = 1U, .max_args = 1U,
    //!     .answer = [&cell = p_mission.cell()](std::vector<std::string> const& p_args)
    //!         -> std::optional<double>
    //!     { return cell.requirePose(p_args[0]).position.z; } });
    //! // in a scenario: (> (height red_cube) 0.1)
    //! @endcode
    //!
    //! @param p_query Name, number of arguments and answer; it reads the
    //!   truth and must not change the world.
    //! @throws std::invalid_argument when the name is already a query.
    // -------------------------------------------------------------------------
    void addQuery(ConditionQuery p_query);

    //! @return The queries of the cell: built in, then added.
    [[nodiscard]] std::vector<ConditionQuery> const& queries() const
    {
        return m_queries;
    }

    //! @return Peak count of simultaneous contacts (floor excluded) since
    //!   the last reset, whatever the bodies.
    [[nodiscard]] int maxContacts() const
    {
        return m_max_contacts;
    }

    // --- Described world: what the robot was told ----------------------------

    // -------------------------------------------------------------------------
    //! Pose of an entity as the world file describes it at the start, not
    //! as it is now: a prior the robot may plan from. Robot frames come from
    //! its own kinematics.
    //! @param p_reference @c entity or @c entity.frame.
    //! @return The pose in the world frame.
    //! @throws std::invalid_argument for an unknown entity or frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireDescribedPose(std::string_view p_reference) const;

    // --- The scene -----------------------------------------------------------

    // -------------------------------------------------------------------------
    //! Change the physics settings before @ref activate builds the engine. A
    //! scenario can choose a moving base, gravity compensation, step size and
    //! rotor settings. The world still adds its floor.
    //!
    //! @code
    //! void Walk::setup(robotik::Simulation& p_mission)
    //! {
    //!     p_mission.cell().physicsOptions().floating_base = true;
    //!     p_mission.cell().physicsOptions().gravity_compensation = false;
    //! }
    //! @endcode
    //!
    //! @return The options, to change in place.
    // -------------------------------------------------------------------------
    [[nodiscard]] MujocoOptions& physicsOptions()
    {
        return m_physics_options;
    }

    // -------------------------------------------------------------------------
    //! The world of another simulator, for a scenario with
    //! @c physics: { backend: external }: the host writes there what that
    //! simulator sends, before each step and before a reset.
    //! @return The world, or null with another backend.
    // -------------------------------------------------------------------------
    [[nodiscard]] ExternalWorld* external()
    {
        return m_external.get();
    }

    //! @copydoc external()
    [[nodiscard]] ExternalWorld const* external() const
    {
        return m_external.get();
    }

    //! @return Entity of the Z-up frame of the world, at its origin: the
    //!   parent of the props.
    [[nodiscard]] compages::world::Entity worldFrame() const
    {
        return m_frame;
    }

    //! @return ECS entity of @p p_id (props, primitive bodies, rendered
    //!   models), or an empty handle. Find it again at each use.
    [[nodiscard]] compages::world::Entity entity(std::string_view p_id);

    // -------------------------------------------------------------------------
    //! Adds a primitive drawn for the eye only (beam, trail), in the Z-up
    //! world frame. It is not an entity of the world: nothing collides with
    //! it, and assertions cannot name it.
    //! @param p_object Shape, size and color.
    //! @return The new entity.
    // -------------------------------------------------------------------------
    compages::world::Entity decorate(ecs::Shape const& p_object);

    // --- Getters -------------------------------------------------------------

    //! @return What the cell was built from: robots, objects, physics.
    [[nodiscard]] CellDesc const& desc() const
    {
        return m_desc;
    }

    //! @return The ECS world of the entities.
    [[nodiscard]] compages::world::World& world()
    {
        return m_world;
    }

    //! @return What a 3D view follows: the world, each step, the cameras
    //!   that wait for pictures (@ref SceneFeed).
    [[nodiscard]] SceneFeed& feed()
    {
        return m_feed;
    }

    //! @copydoc feed()
    [[nodiscard]] SceneFeed const& feed() const
    {
        return m_feed;
    }

private:

    //! A world entity once built.
    struct Record
    {
        EntityDesc const* spec = nullptr;
        //! ECS entity: props, primitive bodies, rendered models. May be empty.
        compages::world::Entity entity;
        //! Root body in the physics backend (bodies).
        std::string body;
        //! Backend bodies of the entity, for contacts.
        std::unordered_set<std::string> links;
        //! Frames of a body model, at its root (neutral configuration).
        std::shared_ptr<Kinematics> frames;
        //! Where the entity starts (world frame) before randomization.
        Pose nominal{ Vector3::ZERO, Quaternion{} };
        //! Pose captured at the start of the episode.
        Pose initial{ Vector3::ZERO, Quaternion{} };
        //! Peak contacts with other entities (floor excluded).
        int peak_contacts = 0;
    };

    //! The robots, the devices and the entities of the world.
    void build();
    //! First part of @ref activate: one physics for every robot, then the
    //! home position held with it.
    [[nodiscard]] Result<void> buildPhysics();
    //! Actuators and sensors of one robot and of its mounted tool.
    void buildDevices(RobotRuntime& p_robot,
                      EntityDesc const& p_spec,
                      EntityDesc const* p_tool);
    //! Builds the ECS entity of one world entity (shape or model).
    void buildRecord(Record& p_record);
    //! Copies the physics poses of the bodies to their ECS entities.
    void syncBodies();

    // -------------------------------------------------------------------------
    //! Updates the shared transforms once for all robots and fixed devices.
    // -------------------------------------------------------------------------
    void syncScenes();
    //! Counts the contacts of each entity after a step.
    void track();
    //! Record of entity @p_id, or null.
    [[nodiscard]] Record const* record(std::string_view p_id) const;
    //! Record of entity @p_id; throws std::invalid_argument if none.
    [[nodiscard]] Record const& require(std::string_view p_id) const;
    //! World pose of an entity from the file, its attachment resolved.
    [[nodiscard]] Pose resolveNominal(EntityDesc const& p_spec) const;
    //! True pose of a frame of an entity (empty frame: its origin).
    [[nodiscard]] Pose framePose(Record const& p_record,
                                 std::string_view p_frame) const;
    //! The same with the entity at @p p_base; throws std::invalid_argument for
    //! a frame that it does not have.
    [[nodiscard]] static Pose framePose(Record const& p_record,
                                        std::string const& p_frame,
                                        Pose const& p_base);
    //! Contacts of the entity with other entities, floor excluded.
    [[nodiscard]] int contactsOf(Record const& p_record,
                                 std::vector<Contact> const& p_contacts) const;
    //! Fixes each robot with an attach on the link of its carrier
    //! (RoboticCell::mount).
    void mountRobots();
    //! Plugs a KinematicBase on every robot with a mobile base actuator,
    //! except at dynamic locomotion and with another simulator.
    void plugMobileBases();
    //! The queries every cell answers (see @ref requireQuery).
    [[nodiscard]] std::vector<ConditionQuery> builtinQueries() const;
    //! Answers @c (inside object container).
    [[nodiscard]] bool isInside(Record const& p_object,
                                Record const& p_container) const;
    //! Answers @c (touching a b), or @c (on upper lower) with @p p_on.
    [[nodiscard]] bool
    isTouching(Record const& p_upper, Record const& p_lower, bool p_on) const;
    //! The gripper of a resource; throws std::invalid_argument for another one.
    [[nodiscard]] VacuumGripper const&
    requireGripper(std::string const& p_name) const;

    //! ECS world of the entities.
    //! The factory owns the world. The constructor borrows one.
    std::unique_ptr<compages::world::World> m_owned_world;
    compages::world::World& m_world;
    //! What the cell was built from.
    CellDesc m_desc;
    //! Options of the physics built by @ref activate (see physicsOptions).
    MujocoOptions m_physics_options;
    //! True once the physics is built (@ref activate).
    bool m_physics_built = false;
    //! Robots the cell moves outside the physics: mobile bases with a
    //! KinematicBase, the robots they carry with KinematicJoints.
    std::vector<RobotRuntime const*> m_moved_bases;
    //! The world of another simulator; null with another backend.
    std::shared_ptr<ExternalWorld> m_external;
    //! The entities of each robot, in the order of @ref runtimes(); the
    //! cell (the base) is destroyed after them.
    std::vector<std::unique_ptr<RobotScene>> m_scenes;
    //! The entities of the devices of the cell.
    std::unique_ptr<RobotScene> m_devices_scene;
    //! Z-up frame of the world entities (Compages is Y-up).
    compages::world::Entity m_frame;
    //! One per world entity, in file order (a tool in storage has none).
    std::vector<Record> m_records;
    //! World queries of the conditions: built-in, then added ones.
    std::vector<ConditionQuery> m_queries;
    //! Peak count of simultaneous contacts.
    int m_max_contacts = 0;
    //! Robots (ids) that carried a prop through container walls. Sticky
    //! until reset.
    std::unordered_set<std::string> m_prop_penetration;
    //! How the grippers hold objects, one model per level in use.
    std::vector<std::unique_ptr<GraspModel>> m_grasps;
    //! The entity each gripper holds (truth, written by the grasp models).
    std::unique_ptr<HeldObjects> m_held;
    //! Last member: destroyed first, its views let go of the world while
    //! the entities still exist.
    SceneFeed m_feed;
};

} // namespace robotik
