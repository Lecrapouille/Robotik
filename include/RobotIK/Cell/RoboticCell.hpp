// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RoboticCell.hpp
//! Runs the robots and objects in one work area, with shared physics. It stores
//! their actual positions. A Mission adds the decisions and work for the
//! robots.
//!
//! A *cell* is the place where robots work, as in a factory (see
//! doc/reference/glossary.md). This class is the physical part only: what
//! exists, how it moves, where it really is. What the robots must do (a
//! controller, skills, beliefs, faults) is a @ref robotik::Mission, one
//! layer above; the skills never see this class.
//!
//! @par Contract
//! - Promises: same description and same seed, same world. The truth
//!   (@ref robotik::RoboticCell::requirePose,
//!   @ref robotik::RoboticCell::requireQuery, @ref robotik::RoboticCell::held)
//!   is for metrics, assertions and RL rewards; @c make @c check-layers
//!   compiles the skills and the planner without this header.
//! - Expects: @ref robotik::RoboticCell::connect once, then one
//!   @ref robotik::RoboticCell::step per control period.
//! - Errors: a description that cannot be built throws @c std::runtime_error
//!   in the constructor; a name written in C++ that the world does not have
//!   throws @c std::invalid_argument (methods that start with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Backends/External/ExternalWorld.hpp"
#include "RobotIK/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Cell/CellDesc.hpp"
#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RobotScene.hpp"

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

class GraspModel;  // Cell/Grasp/GraspModel.hpp, private to the core
class HeldObjects; // Cell/Grasp/GraspModel.hpp, private to the core
class Kinematics;
class MujocoBackend;

namespace ecs
{
struct Shape;
}

// ****************************************************************************
//! Robots and objects in one world, with one physics, replayable from a
//! seed.
//!
//! A cell adds objects, a floor and shared physics to its robots. It also
//! manages held objects and stores actual positions for result measurements. It
//! does not choose the robot work. A @ref Mission makes those decisions.
//!
//! When: a mission builds one; a program that only wants robots and
//! objects moving in a physics, without a job, uses it alone.
//!
//! The constructor creates robots, devices and world objects from the
//! description. Call @ref connect after the scenario logic selects its physics
//! settings or driver. Each step first makes failed devices safe. It then
//! advances the shared physics, updates visible objects, reads sensors, updates
//! held objects and records contacts.
//!
//! Guarantees: the same description and the same seed give the same world.
//! Limits: no controller, no skill, no belief here (see @ref Mission).
//!
//! @code
//! robotik::RoboticCell cell(world, std::move(desc));
//! cell.connect();
//! cell.reset(robotik::Seed{ 1 });
//! cell.step(robotik::Seconds(0.01));
//! double const x = cell.requirePose("cube").position.x;   // truth
//! @endcode
// ****************************************************************************
class RoboticCell
{
public:

    RoboticCell(RoboticCell const&) = delete;
    RoboticCell& operator=(RoboticCell const&) = delete;

    // -------------------------------------------------------------------------
    //! Builds the robots, their devices and the entities of the description.
    //! The physics is built later by @ref connect.
    //! @param p_world ECS world receiving the entities; it must outlive the
    //!   cell.
    //! @param p_desc What to build: robots, objects, physics fidelity.
    //! @param p_view Rendering hooks, or null for a headless run.
    //! @throws std::runtime_error when the description breaks a rule of
    //!   @ref validate or a model cannot be loaded.
    // -------------------------------------------------------------------------
    RoboticCell(compages::world::World& p_world,
                CellDesc p_desc,
                SceneView* p_view = nullptr);
    ~RoboticCell();

    // -------------------------------------------------------------------------
    //! Builds the shared MuJoCo physics and connects every robot to it,
    //! unless a robot already has a backend (a scenario logic plugged its
    //! own); then holds the home posture of each robot and activates the
    //! runtimes (RobotRuntime::activate): no device may be added after it.
    // -------------------------------------------------------------------------
    void connect();

    // -------------------------------------------------------------------------
    //! Advances the world by one step: failed actuators to their safe state,
    //! the physics, the bodies, the sensors, the grasps, the contacts.
    //! @param p_dt Duration of the step.
    //! @throws std::invalid_argument when @p p_dt is not positive.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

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
    //! Gives the cell another clock than the simulated one, e.g. a
    //! @ref SteadyClock for real robots: one time for all the robots and
    //! all the decisions. By default the cell owns a @ref SimulatedClock that
    //! follows the time of its physics.
    //! @param p_clock The clock to read; not owned. It is reset with the
    //!   cell.
    // -------------------------------------------------------------------------
    void useClock(Clock& p_clock)
    {
        m_clock = &p_clock;
    }

    // -------------------------------------------------------------------------
    //! Gives the hour at the start of each run of the simulated clock (the
    //! @c clock: section of a scenario). A clock given by @ref useClock
    //! keeps its own hour (a @ref SteadyClock reads the computer).
    //! @param p_time Time since midnight, e.g. @c parseTimeOfDay("09:40").
    // -------------------------------------------------------------------------
    void setStartOfDay(Seconds p_time)
    {
        m_simulated_clock.setStartOfDay(p_time);
    }

    // --- The robots ----------------------------------------------------------

    // -------------------------------------------------------------------------
    //! The robot of a cell that has one, as its skills see it. A cell with
    //! several robots has no implicit one: name it with @ref requireRobot.
    //! @return The only robot.
    //! @throws std::logic_error when the cell has several robots.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& robot()
    {
        return runtime().robot();
    }

    //! @copydoc robot()
    [[nodiscard]] Robot const& robot() const
    {
        return onlyRuntime().robot();
    }

    // -------------------------------------------------------------------------
    //! @param p_id Robot entity id, written in C++ (@c "left").
    //! @return The robot, as its skills see it.
    //! @throws std::invalid_argument when the cell has no such robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& requireRobot(std::string_view p_id)
    {
        return requireRuntime(p_id).robot();
    }

    //! @copydoc requireRobot(std::string_view)
    [[nodiscard]] Robot const& requireRobot(std::string_view p_id) const
    {
        return requireRuntime(p_id).robot();
    }

    //! @return The robot of entity @p p_id (an id read in a file), or null.
    [[nodiscard]] Robot* findRobot(std::string_view p_id);

    //! @copydoc findRobot(std::string_view)
    [[nodiscard]] Robot const* findRobot(std::string_view p_id) const;

    //! @return Every robot as its skills see it, read only, in world file
    //!   order (the first is @ref robot()).
    [[nodiscard]] std::vector<Robot const*> const& robots() const
    {
        return m_robot_views;
    }

    // -------------------------------------------------------------------------
    //! What runs the robot of a cell that has one: its true base, its
    //! backend, its entities, its writable sensors (see @ref RobotRuntime).
    //! @throws std::logic_error when the cell has several robots: name one
    //!   with @ref requireRuntime.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& runtime()
    {
        return const_cast<RobotRuntime&>(std::as_const(*this).onlyRuntime());
    }

    //! @copydoc runtime()
    [[nodiscard]] RobotRuntime const& runtime() const
    {
        return onlyRuntime();
    }

    // -------------------------------------------------------------------------
    //! @param p_id Robot entity id, written in C++ (@c "left").
    //! @return What runs the robot.
    //! @throws std::invalid_argument when the cell has no such robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& requireRuntime(std::string_view p_id);

    //! @copydoc requireRuntime(std::string_view)
    [[nodiscard]] RobotRuntime const& requireRuntime(std::string_view p_id) const;

    //! @return What runs robot @p p_id (an id read in a file), or null.
    [[nodiscard]] RobotRuntime* findRuntime(std::string_view p_id);

    //! @copydoc findRuntime(std::string_view)
    [[nodiscard]] RobotRuntime const* findRuntime(std::string_view p_id) const;

    //! @return What runs every robot, in world file order.
    [[nodiscard]] std::vector<std::unique_ptr<RobotRuntime>> const& runtimes()
    {
        return m_robots;
    }

    //! @return What runs every robot, read only, in world file order.
    [[nodiscard]] std::vector<RobotRuntime const*> const& runtimes() const
    {
        return m_runtime_views;
    }

    //! @return The resource manager every robot of the cell shares.
    [[nodiscard]] ResourceManager& getResources()
    {
        return *m_resources;
    }

    //! @copydoc getResources()
    [[nodiscard]] ResourceManager const& getResources() const
    {
        return *m_resources;
    }

    // -------------------------------------------------------------------------
    //! The devices fixed to the cell (world file @c cell:), as a robot
    //! without joints and with the id @c cell: a camera above the table, a
    //! speaker of the hall. Their resources are @c cell.<device>. It is not
    //! in @ref robots(): a skill reads it through @c CellContext::devices.
    //!
    //! A plugin adds its own devices here in its setup, as on a robot:
    //! @code
    //! robotik::Camera const& top = p_mission.cell().getDevices().robot()
    //!     .requireSensor<robotik::Camera>("top_camera");
    //! @endcode
    //! @return What runs the devices of the cell; always there, without
    //!   devices when the world declares none.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& getDevices()
    {
        return *m_devices;
    }

    //! @copydoc getDevices()
    [[nodiscard]] RobotRuntime const& getDevices() const
    {
        return *m_devices;
    }

    // -------------------------------------------------------------------------
    //! @param p_runtime A robot of this cell, or its devices.
    //! @return The entities that draw it (root, links, sensor readings).
    //! @throws std::logic_error if @p p_runtime is not of this cell.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotScene& getScene(RobotRuntime const& p_runtime);

    //! @copydoc getScene(RobotRuntime const&)
    [[nodiscard]] RobotScene const&
    getScene(RobotRuntime const& p_runtime) const;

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
    //! (@c VacuumGripper::getLabel).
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
    [[nodiscard]] std::vector<ConditionQuery> const& getQueries() const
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
    //! Change the physics settings before @ref connect builds the engine. A
    //! scenario can choose a moving base, gravity compensation, step size and
    //! rotor settings. The world still adds its floor.
    //!
    //! @code
    //! void Walk::setup(robotik::Mission& p_mission, robotik::SceneView*)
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

    //! @return Time since the reset: the time of the physics in a simulation
    //!   (see @ref useClock).
    [[nodiscard]] Seconds time() const
    {
        return m_clock->now();
    }

    //! @return The hour now, as the time since midnight (see
    //!   @ref setStartOfDay): what a reception robot compares with the
    //!   time of a meeting.
    [[nodiscard]] Seconds getTimeOfDay() const
    {
        return m_clock->getTimeOfDay();
    }

    //! @return What the cell was built from: robots, objects, physics.
    [[nodiscard]] CellDesc const& getDesc() const
    {
        return m_desc;
    }

    //! @return True when no camera has a picture (headless, or no camera).
    [[nodiscard]] bool isBlind() const
    {
        return m_blind;
    }

    //! @return The ECS world of the entities.
    [[nodiscard]] compages::world::World& getWorld()
    {
        return m_world;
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
    void build(SceneView* p_view);
    //! Actuators and sensors of one robot and of its mounted tool.
    void buildDevices(RobotRuntime& p_robot,
                      EntityDesc const& p_spec,
                      EntityDesc const* p_tool,
                      SceneView* p_view);
    //! Builds the ECS entity of one world entity (shape or model).
    void buildRecord(Record& p_record, SceneView* p_view);
    //! Free boxes, container walls and grasp welds of the rigid props.
    void addRigidProps(MujocoBackend& p_physics);
    //! Builds the shared MuJoCo physics and connects every robot to it.
    void connectBackend();
    //! The runtime of the only robot; throws std::logic_error when the cell
    //! has several robots.
    [[nodiscard]] RobotRuntime const& onlyRuntime() const;
    //! Robot that carries @p_spec: a robot itself, the robot a tool is
    //! mounted on, else the host robot of the physics (a body, a prop).
    [[nodiscard]] RobotRuntime const& ownerOf(EntityDesc const& p_spec) const;
    //! MuJoCo prefix of the names of robot @p_id (empty for the first).
    [[nodiscard]] std::string prefixOf(std::string_view p_id) const;
    //! Copies the physics poses of the bodies to their ECS entities.
    void syncBodies();
    //! Counts the contacts of each entity after a step.
    void track();
    //! Moves the simulated clock to the time of the physics; does nothing
    //! with a clock given by @ref useClock.
    void syncClock();
    //! Record of entity @p_id, or null.
    [[nodiscard]] Record const* record(std::string_view p_id) const;
    //! Record of entity @p_id; throws std::invalid_argument if none.
    [[nodiscard]] Record const& require(std::string_view p_id) const;
    //! World pose of an entity from the file, its attachment resolved.
    [[nodiscard]] Pose resolveNominal(EntityDesc const& p_spec) const;
    //! True pose of a frame of an entity (empty frame: its origin).
    [[nodiscard]] Pose framePose(Record const& p_record,
                                 std::string_view p_frame) const;
    //! Contacts of the entity with other entities, floor excluded.
    [[nodiscard]] int contactsOf(Record const& p_record,
                                 std::vector<Contact> const& p_contacts) const;
    //! The queries every cell answers (see @ref requireQuery).
    [[nodiscard]] std::vector<ConditionQuery> builtinQueries() const;

    //! ECS world of the entities.
    compages::world::World& m_world;
    //! What the cell was built from.
    CellDesc m_desc;
    //! Options of the physics built by connectBackend (see physicsOptions).
    MujocoOptions m_physics_options;
    //! The world of another simulator; null with another backend.
    std::shared_ptr<ExternalWorld> m_external;
    //! Rendering hooks, or null.
    SceneView* m_view = nullptr;
    //! One for all the robots of the world.
    std::shared_ptr<ResourceManager> m_resources;
    //! Every robot, in world file order.
    std::vector<std::unique_ptr<RobotRuntime>> m_robots;
    //! The same runtimes, read only, for @ref runtimes() const.
    std::vector<RobotRuntime const*> m_runtime_views;
    //! The robots as the skills see them, read only, for @ref robots().
    std::vector<Robot const*> m_robot_views;
    //! The host robot: its backend is the physics that every robot
    //! shares, advanced once per step (internal; the API has no implicit robot). Without robot, the
    //! devices of the cell.
    RobotRuntime* m_robot = nullptr;
    //! The devices fixed to the cell: a robot without joints, and without
    //! backend unless the cell has no robot.
    std::unique_ptr<RobotRuntime> m_devices;
    //! The entities of each robot, in the order of @ref m_robots; declared
    //! after the runtimes, so destroyed before them.
    std::vector<std::unique_ptr<RobotScene>> m_scenes;
    //! The entities of the devices of the cell.
    std::unique_ptr<RobotScene> m_devices_scene;
    //! Z-up frame of the world entities (Compages is Y-up).
    compages::world::Entity m_frame;
    //! One per world entity, in file order (a tool in storage has none).
    std::vector<Record> m_records;
    //! No camera has a render source.
    bool m_blind = true;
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
    //! The default clock: the time of the physics.
    SimulatedClock m_simulated_clock;
    //! The clock of the cell: @ref m_simulated_clock or the one of
    //! @ref useClock.
    Clock* m_clock = &m_simulated_clock;
};

} // namespace robotik
