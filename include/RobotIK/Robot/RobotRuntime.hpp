// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotRuntime.hpp
//! Runs one robot and updates its measurements. It owns the
//! @ref robotik::Robot that the skills get, and it alone holds what a skill
//! must not touch: the backend, the true position of the robot, and the
//! values that only the sensors write. It runs without a scene.
//!
//! A skill includes @c Robot.hpp and gets a @ref robotik::Robot from
//! @ref robotik::RobotRuntime::robot: it reads the measures and sends
//! commands.
//!
//! @par Contract
//! - Promises: a skill cannot reach what this class holds: the
//!   @ref robotik::Robot does not store it, and @c make @c check-layers
//!   compiles @c Autonomy/ without this header.
//! - Expects: the devices and the backend are added while the runtime is
//!   configured; then @ref robotik::RobotRuntime::activate, then one
//!   @ref robotik::RobotRuntime::step per control period. A step never
//!   activates: before @c activate or after @c deactivate it moves nothing
//!   and answers @c StepStatus::NOT_ACTIVE (a @c std::unique_ptr<RobotScene> activates
//!   its runtime at its first step).
//! - Promises: after @ref robotik::RobotRuntime::activate, a step of a robot
//!   without sensors allocates no memory (checked by @c make @c rt-witness),
//!   even when the backend loses the link and gets it back.
//! - Errors: an unknown joint name throws @c std::invalid_argument; a URDF
//!   that cannot be read throws @c std::runtime_error (use
//!   @ref robotik::RobotScene::open for a @c Result).
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/PhysicsWorld.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/Hardware.hpp"
#include "RobotIK/Robot/Motion/MotionMonitor.hpp"
#include "RobotIK/Hal/ToolMount.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Runs a robot. At each step, it moves the joints (in the simulator or on
//! the real robot), then reads the sensors.
//!
//! A skill uses the same @ref Robot API in tests, simulation and hardware: read
//! measurements and send commands. The runtime holds operations reserved for
//! the program running the robot. These include setting measurements, advancing
//! physics, changing sensors and reading actual simulated positions. Its caller
//! is a @ref SimulatedCell, a test or @ref robotik::RobotScene::open.
//!
//! How: @ref connect plugs a backend, the part that really moves the
//! joints (MuJoCo in simulation, a driver on hardware, see
//! @ref RobotBackend). Then @ref step, once per control period, keeps the
//! failed actuators safe, moves the backend, and reads the sensors. A
//! runtime without a backend still works: the joints move only when the
//! code places them, which is enough for kinematics tests.
//!
//! The runtime owns a @ref Robot because it runs a robot rather than being one.
//! Skills receive only that Robot. They cannot reach the runtime driver or
//! actual base position. @c runtime.robot() makes this boundary visible at
//! the call site.
//!
//! The runtime reads the joints and their limits from the URDF.
//!
//! Why stages (@ref Stage): a motor loop must finish its work before the
//! next period, every period. An allocation or a search by name has no
//! bounded duration, so everything slow happens before the robot runs:
//! devices and backend are added while the runtime is @c CONFIGURED,
//! @ref prepare reserves the memory of the loop and finds the handles,
//! @ref activate allows @ref step. A device added later would need new
//! memory, so it throws. See doc/architecture/14-the-real-time-core.md.
//!
//! Why @ref step returns a status: a lost link is a normal event on a real
//! robot, not a bug. The step says it (@ref StepStatus) instead of
//! throwing, and the actuators are already in their safe state.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::RobotRuntime runtime("arm.urdf");
//! // An actuator gives the skills a name ("arm") for the joints they move.
//! runtime.addActuator<robotik::JointGroup>("arm");
//! // The physics: MuJoCo reads the same URDF.
//! auto physics = std::make_unique<robotik::MujocoBackend>();
//! physics->load("arm.urdf");
//! runtime.connect(std::move(physics));
//! // Start pose: joint2 at 0.3 rad, the others at 0; the arm holds it.
//! runtime.hold({ .angles = { { "joint2", 0.3_rad } } });
//! // Reserve the memory of the loop; no device may be added after this.
//! runtime.activate();
//! while (running)
//! {
//!     // 10 ms of physics, then the sensors; no allocation from here.
//!     if (runtime.step(0.01_s) == robotik::RobotRuntime::StepStatus::UNHEALTHY)
//!         std::cerr << runtime.health().why << std::endl;
//! }
//! robotik::Robot& robot = runtime.robot(); // what a skill gets
//! @endcode
// ****************************************************************************
class RobotRuntime final: private compages::NotCopiable
{
    // It steps several robots together: the parts of their steps are mixed.
    friend class RoboticCell;
    // What the libraries and the tests use, and a program does not.
    friend struct RuntimeInternals;

public:

    // -------------------------------------------------------------------------
    //! Loads the URDF into the kinematics and the joints.
    //! @param p_urdf URDF of the robot.
    //! @param p_tool Tool mounted on the robot (URDF, flange and mount
    //!   links), or none.
    //! @param p_resources Shared with the other robots of the cell that makes
    //!   this one and steps it, or null for a robot alone.
    //! @throws std::runtime_error if the URDF or the tool cannot be loaded.
    // -------------------------------------------------------------------------
    explicit RobotRuntime(std::filesystem::path const& p_urdf,
                          ToolMount const& p_tool = {},
                          std::shared_ptr<ResourceManager> p_resources = {});

    // -------------------------------------------------------------------------
    //! Same, for a model that the program holds: no file is read, but the one
    //! of the tool.
    // -------------------------------------------------------------------------
    explicit RobotRuntime(Urdf const& p_urdf,
                          ToolMount const& p_tool = {},
                          std::shared_ptr<ResourceManager> p_resources = {});

    ~RobotRuntime();

    // ************************************************************************
    //! Where the runtime is in its life: @ref prepare goes from CONFIGURED
    //! to PREPARED, @ref activate to ACTIVE; @ref deactivate goes back to
    //! PREPARED, @ref cleanup to CONFIGURED.
    // ************************************************************************
    enum class Stage
    {
        //! Built from the URDF: devices and backend may be added.
        CONFIGURED,
        //! Memory of the cycle reserved, devices fixed; not running.
        PREPARED,
        //! Running: @ref step is allowed.
        ACTIVE,
    };

    // ************************************************************************
    //! What happened in one @ref step.
    // ************************************************************************
    enum class StepStatus
    {
        //! The backend drives the robot.
        OK,
        //! The backend lost the robot: the actuators are in their safe
        //! state (see @ref health).
        UNHEALTHY,
        //! Refused: the period is not positive and finite; nothing moved.
        INVALID_PERIOD,
        //! Refused: the runtime is not active (@ref activate); nothing
        //! moved. A step never starts a robot by itself: the program
        //! says when the drivers are ready, and a stopped robot stays stopped.
        NOT_ACTIVE,
        //! Refused: the robot belongs to a cell; nothing moved. Step the cell
        //! (@c RoboticCell::step): alone, this robot would move the physics
        //! and the clock of the others.
        IN_CELL,
    };

    // -------------------------------------------------------------------------
    //! @return The robot as a skill sees it: joints, read-only sensors,
    //!   actuators, kinematics, estimated base. Give this to the skills.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& robot()
    {
        return m_robot;
    }

    // -------------------------------------------------------------------------
    //! @copydoc robot()
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot const& robot() const
    {
        return m_robot;
    }

    // -------------------------------------------------------------------------
    //! Reserves the memory of the cycle and fixes the devices: after it,
    //! @ref addSensor, @ref addActuator and @ref connect throw. Allocation
    //! is allowed here, not in @ref step. Does nothing when already
    //! prepared or active.
    //! @return Why a sensor does not fit the robot (a link it names is not
    //!   there); the runtime then stays configured.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare();

    // -------------------------------------------------------------------------
    //! Says what the motors are and what @ref activate asks of a real machine.
    //! @ref configure calls it with the profile of a @ref RobotSetup.
    //! @throws std::logic_error once the runtime is prepared.
    // -------------------------------------------------------------------------
    void setHardware(HardwareProfile p_profile)
    {
        requireConfigured("setHardware");
        m_hardware = std::move(p_profile);
    }

    //! @return The motors and the requirements; empty when nobody gave them.
    [[nodiscard]] HardwareProfile const& hardware() const
    {
        return m_hardware;
    }

    // -------------------------------------------------------------------------
    //! Gives the robot the errors of its own encoders, measured on this
    //! machine. From now on the joints have the positions of the model, and the
    //! driver still works with what its encoders read.
    //!
    //! @ref activate then checks the machine: its serial number is the one of
    //! the calibration.
    //! @param p_calibration From @ref loadCalibration. It replaces the one
    //!   before.
    //! @return Why it does not fit: another model, an unknown joint, a wrong
    //!   unit, or a robot that is active. The robot is then unchanged.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> setCalibration(Calibration p_calibration);

    // -------------------------------------------------------------------------
    //! Starts the robot: prepares it if needed, starts the backend
    //! (@c RobotBackend::activate: the drives of a real robot), then allows
    //! @ref step. Does nothing when already active. Call it again after a
    //! refusal, when the drives are ready: a @ref step of a runtime that is
    //! not active moves nothing and answers @c StepStatus::NOT_ACTIVE.
    //!
    //! A real robot starts where it is, not at its home position: the runtime
    //! reads the encoders once, and every joint that is not released holds the
    //! position measured. A command given before @ref activate is forgotten. To
    //! go home, ask for a move (the skill @c Home). A simulator
    //! (@ref isSimulated) starts in the posture given by @ref hold.
    //!
    //! The checks come before the drives have power: the right machine, a
    //! link that works, a measure of every joint, and each joint inside its
    //! limits (0.05 rad or
    //! 5 mm of margin). After a refusal, @ref JointSet::position still gives
    //! what was read.
    //! @return Why the robot did not start: a sensor that does not fit
    //!   (@ref prepare), a machine that is not the one expected
    //!   (@ref RobotBackend::identity, before the drives have power), the words
    //!   of the backend that refused, or a joint
    //!   without a valid position (also in @ref health); the runtime then stays
    //!   prepared.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> activate();

    // -------------------------------------------------------------------------
    //! Stops the robot: every actuator writes its safe state, the backend
    //! gets it and stops (@c RobotBackend::deactivate), and @ref step moves
    //! nothing until @ref activate. The reserved memory stays.
    // -------------------------------------------------------------------------
    void deactivate();

    // -------------------------------------------------------------------------
    //! A person says that the robot may move again after a lost link or an
    //! emergency stop (@ref health). Without it, a real robot whose link is
    //! back stays still: somebody may have a hand in it. The joints then hold
    //! the position measured now, and every older command is forgotten.
    //!
    //! It makes the checks of @ref activate again: during the loss, somebody may
    //! have plugged another machine, or moved a joint outside its limits. So it
    //! asks the hardware (@ref RobotBackend::identity) and may wait for it.
    //!
    //! Call it from a button or a console, after a look at the robot, never
    //! from a skill nor in a loop: an automatic answer removes the protection.
    //! A call to @ref deactivate then @ref activate does the same. A simulator
    //! (@c PhysicsWorld) does not need it: its link comes back alone.
    //! @return Why the robot cannot move yet: the link is still lost, another
    //!   machine answers, or a joint has no valid position or is outside its
    //!   limits. Nothing to do is a success.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> acknowledge();

    // -------------------------------------------------------------------------
    //! Gives back the memory of the cycle and allows devices again. The
    //! robot must be deactivated first.
    //! @throws std::logic_error if the runtime is active.
    // -------------------------------------------------------------------------
    void cleanup()
    {
        if (m_stage == Stage::ACTIVE)
        {
            raise<std::logic_error>("RobotRuntime::cleanup: deactivate robot '" +
                                    m_robot.id() + "' first");
        }
        release();
    }

    // -------------------------------------------------------------------------
    //! Gives the robot its backend: what moves the joints from now on.
    //! Add the sensors first: a backend reads them when it is plugged
    //! (MuJoCo makes a force/torque sensor for each one, for example).
    //! @param p_backend Backend, now owned by the runtime.
    //! @throws std::logic_error once the runtime is prepared.
    // -------------------------------------------------------------------------
    void connect(std::unique_ptr<RobotBackend> p_backend)
    {
        requireConfigured("connect");
        plug(std::move(p_backend));
    }

    // -------------------------------------------------------------------------
    //! Makes one control period pass: failed actuators go to their safe
    //! state, the backend sends the commands, the physics of the backend (if
    //! it is one) advances, the backend reads the measures, then the robot
    //! updates its kinematics and its sensors. For a robot alone: the robots
    //! of a cell step together (@c StepStatus::IN_CELL).
    //!
    //! There is no other door: a program cannot send a command without the
    //! checks, nor read without the health.
    //!
    //! It does not throw for a problem of the robot nor for a bad period: it
    //! says it in its result. A sensor supplied by a plugin may throw.
    //! @param p_dt Duration of the step.
    //! @return What happened (@ref StepStatus).
    // -------------------------------------------------------------------------
    StepStatus step(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Starts a new run: clock at zero, joints at their home position (see
    //! @ref hold), base at its start pose (see @ref setStartPose), sensors
    //! without old readings. For a simulation: a real robot that is active
    //! cannot be somewhere else at once, and would jump to its home. Ask for a
    //! move (the skill @c Home), or call @ref deactivate first.
    //! @throws std::logic_error on a real robot that is active.
    // -------------------------------------------------------------------------
    void reset()
    {
        refuseWhileMoving("reset");
        restart();
    }

    // -------------------------------------------------------------------------
    //! Puts the robot in a posture at once and keeps it there: the motors
    //! hold every joint where it is. The posture also becomes the home
    //! position that @ref reset goes back to.
    //! @param p_posture Angles of the joints that turn, lengths of those
    //!   that slide; a joint not in the posture keeps its position.
    //! @throws std::invalid_argument for an unknown joint name, or a joint
    //!   in the wrong table (an angle for a joint that slides).
    //! @throws std::logic_error for a posture given to a real robot that is
    //!   active: it is not there. Without a posture, each joint stays where it
    //!   is.
    // -------------------------------------------------------------------------
    void hold(JointPosture const& p_posture = {})
    {
        if (!p_posture.angles.empty() || !p_posture.lengths.empty())
        {
            refuseWhileMoving("hold");
        }
        JointSet const& joints = m_robot.joints();
        for (auto const& [name, angle] : p_posture.angles)
        {
            if (joints.isPrismatic(joints.require(name)))
            {
                raise<std::invalid_argument>("Joint '" + name +
                                             "' slides: give it a Length");
            }
        }
        for (auto const& [name, length] : p_posture.lengths)
        {
            if (!joints.isPrismatic(joints.require(name)))
            {
                raise<std::invalid_argument>("Joint '" + name +
                                             "' turns: give it Radians");
            }
        }
        holdPosture(p_posture);
    }

    // -------------------------------------------------------------------------
    //! Builds a sensor on the robot and declares its resource.
    //! @tparam T Sensor type (@ref Camera, @ref Imu, ...).
    //! @param p_args Arguments of the constructor of @p T (name first).
    //! @return The new sensor, owned by the robot.
    //! @throws std::invalid_argument on a duplicated name.
    //! @throws std::logic_error once the runtime is prepared.
    // -------------------------------------------------------------------------
    template <std::derived_from<Sensor> T, typename... Args>
    T& addSensor(Args&&... p_args)
    {
        requireConfigured("addSensor");
        return m_robot.m_sensors.add<T>(std::forward<Args>(p_args)...);
    }

    // -------------------------------------------------------------------------
    //! Builds an actuator on the robot and declares its resource.
    //! @tparam T Actuator type (@ref JointGroup, @ref VacuumGripper, ...).
    //! @param p_args Arguments of the constructor of @p T (name first).
    //! @return The new actuator, owned by the robot.
    //! @throws std::invalid_argument on a duplicated name.
    //! @throws std::logic_error once the runtime is prepared.
    // -------------------------------------------------------------------------
    template <std::derived_from<Actuator> T, typename... Args>
    T& addActuator(Args&&... p_args)
    {
        requireConfigured("addActuator");
        return m_robot.m_actuators.add<T>(std::forward<Args>(p_args)...);
    }

    // -------------------------------------------------------------------------
    //! Puts a joint at a position at once, at rest, as if it had always been
    //! there: measure, target and command become the same. For a reset, or
    //! a backend that draws a posture computed elsewhere; not a move (use
    //! @ref JointSet::moveTo for that).
    //! @param p_joint Joint that turns or slides.
    //! @param p_position New position (@c Radians or @c Length).
    //! @throws std::logic_error on a real robot that is active.
    // -------------------------------------------------------------------------
    template <class Position>
    void placeJoint(JointHandle<Position> p_joint, Position p_position)
    {
        refuseWhileMoving("placeJoint");
        JointSet& joints = m_robot.m_joints;
        joints.place(joints.idOf(p_joint), p_position.value());
    }

    // -------------------------------------------------------------------------
    //! Writes where the base really is: the backend calls it after its step
    //! (in simulation it is the truth). With @ref LocalizationFidelity::Truth
    //! the skills read this same pose; otherwise they read what
    //! @ref estimateBase wrote.
    //! @param p_base Pose and velocity in the world.
    // -------------------------------------------------------------------------
    void measureBase(BaseState const& p_base)
    {
        m_true_base = p_base;
        if (m_localization == LocalizationFidelity::Truth)
        {
            m_robot.m_base = p_base;
        }
    }

    // -------------------------------------------------------------------------
    //! Writes where the robot thinks its base is: the result of a
    //! localization algorithm of a plugin (odometry, landmarks). The skills
    //! read it with @ref Robot::base. With @ref LocalizationFidelity::Truth
    //! it does nothing: the skills keep the true base, so the same algorithm
    //! runs under both levels and only the scenario chooses.
    //! @param p_base Estimated pose and velocity in the world.
    // -------------------------------------------------------------------------
    void estimateBase(BaseState const& p_base)
    {
        if (m_localization == LocalizationFidelity::Plugin)
        {
            m_robot.m_base = p_base;
        }
    }

    // -------------------------------------------------------------------------
    //! Where a link really is in the world, from the true base. For the
    //! sensors (a camera sees from where it really is) and the checks of a
    //! scenario; a skill reads @ref Robot::worldPose, from the estimated
    //! base.
    //! @param p_link Link found by @ref Robot::requireLink on this robot.
    //! @throws std::logic_error if @p_link comes from another robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose trueWorldPose(LinkRef const& p_link) const
    {
        m_robot.checkLink(p_link);
        return m_robot.poseFrom(m_true_base, p_link);
    }

    // -------------------------------------------------------------------------
    //! Same as @ref trueWorldPose, found by name each time: slower, for
    //! code that runs once. An empty name gives the base itself.
    //! @param p_frame Link name; empty for the base.
    //! @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireTrueWorldPose(std::string const& p_frame) const
    {
        return p_frame.empty()
                   ? m_true_base.pose
                   : m_true_base.pose * m_robot.requireFramePose(p_frame);
    }

    // -------------------------------------------------------------------------
    //! Chooses where @ref reset puts the base of the robot in the world: a
    //! mobile robot starts there, an arm is bolted there. Default: the
    //! world origin.
    //! @param p_pose Base pose in the world.
    //! @throws std::logic_error on a real robot that is active.
    // -------------------------------------------------------------------------
    void setStartPose(Pose const& p_pose)
    {
        refuseWhileMoving("setStartPose");
        placeBase(p_pose);
    }

    // -------------------------------------------------------------------------
    //! Chooses who writes the base pose that the skills read: a copy of the
    //! truth (a mock, the default) or a localization algorithm of the
    //! plugin (see @ref LocalizationFidelity).
    //! @param p_localization Truth (a mock) or plugin.
    // -------------------------------------------------------------------------
    void setLocalization(LocalizationFidelity p_localization)
    {
        m_localization = p_localization;
    }

    // -------------------------------------------------------------------------
    //! @return Who writes the base pose that the skills read.
    // -------------------------------------------------------------------------
    [[nodiscard]] LocalizationFidelity localization() const
    {
        return m_localization;
    }

    // -------------------------------------------------------------------------
    //! @return Robot clock: the time of the backend after the last step
    //!   (simulated time, or the stamp of the last hardware reading), zero
    //!   at @ref reset. A skill reads the same time in
    //!   @c RobotContext::time, given at each tick.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds time() const
    {
        return m_time;
    }

    // -------------------------------------------------------------------------
    //! @return Where the base really is (sensors, rendering, truth queries).
    // -------------------------------------------------------------------------
    [[nodiscard]] BaseState const& trueBase() const
    {
        return m_true_base;
    }

    // -------------------------------------------------------------------------
    //! @return The sensors, writable: the runtime gives them their image
    //!   source, their noise seed, and forgets their readings. A skill gets
    //!   them read only (@ref Robot::sensors).
    // -------------------------------------------------------------------------
    [[nodiscard]] SensorSet& sensors()
    {
        return m_robot.m_sensors;
    }

    // -------------------------------------------------------------------------
    //! @copydoc sensors()
    // -------------------------------------------------------------------------
    [[nodiscard]] SensorSet const& sensors() const
    {
        return m_robot.m_sensors;
    }

    // -------------------------------------------------------------------------
    //! @return The resources, writable: a fault marks one as failed and
    //!   back, a new device adds its own.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager& resources()
    {
        return *m_robot.m_resources;
    }

    // -------------------------------------------------------------------------
    //! @return The geometry model of the robot (Pinocchio), writable: a
    //!   backend or a tool change updates it; a skill only reads it.
    // -------------------------------------------------------------------------
    [[nodiscard]] Kinematics& kinematics()
    {
        return m_robot.m_kinematics;
    }

    // -------------------------------------------------------------------------
    //! @return What moves the joints (MuJoCo, a driver), or null before
    //!   @ref connect.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotBackend* backend()
    {
        return m_backend.get();
    }

    // -------------------------------------------------------------------------
    //! @copydoc backend()
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotBackend const* backend() const
    {
        return m_backend.get();
    }

    // -------------------------------------------------------------------------
    //! @return The simulated world of the backend (rays, contacts, bodies,
    //!   welds), or null on hardware and without a backend. Simulated
    //!   sensors, the truth and the grasp models read it; a skill never.
    // -------------------------------------------------------------------------
    [[nodiscard]] PhysicsWorld* physics()
    {
        return m_physics;
    }

    // -------------------------------------------------------------------------
    //! @copydoc physics()
    // -------------------------------------------------------------------------
    [[nodiscard]] PhysicsWorld const* physics() const
    {
        return m_physics;
    }

    // -------------------------------------------------------------------------
    //! @return True when no real machine moves: a simulator, a model
    //!   (@ref RobotBackend::isSimulated), or no backend at all.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isSimulated() const
    {
        return m_simulated;
    }

    // -------------------------------------------------------------------------
    //! @return Whether the backend drives the robot, read after the last
    //!   step (see @ref RobotBackend::Health). While it is not, every
    //!   actuator is in its safe state and its resource is failed. On a real
    //!   robot, a link that is back is not enough: see @ref acknowledge.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotBackend::Health const& health() const
    {
        return m_health;
    }

    // -------------------------------------------------------------------------
    //! @return Acceleration, jerk and tracking error of the measured joints,
    //!   updated after each step, cleared by @ref reset.
    // -------------------------------------------------------------------------
    [[nodiscard]] MotionMonitor const& motionMonitor() const
    {
        return m_motion_monitor;
    }

    // -------------------------------------------------------------------------
    //! @return Where the runtime is in its life (see @ref activate).
    // -------------------------------------------------------------------------
    [[nodiscard]] Stage stage() const
    {
        return m_stage;
    }

private:

    //! Where the robot is between a loss of its link and the agreement of a
    //! person. A simulator knows the first two only.
    enum class Link : std::uint8_t
    {
        UP,     //!< The commands of the program go out.
        LOST,    //!< No link: the joints are asked to stay where they were.
        BLIND,   //!< Back, and no position to hold: no target is sent.
        WAITING, //!< Back, held where it is now, until @ref acknowledge.
        REFUSED  //!< Another machine answers: no target is sent.
    };

    // -------------------------------------------------------------------------
    //! Writes what the encoder of a joint reads: the backend calls it after
    //! each physics step, a driver after each reading. It is the only way to
    //! change what the skills read as the joint position: a skill cannot
    //! write it.
    //! @param p_joint Joint that turns (@c Revolute) or slides
    //!   (@c Prismatic): the unit of the values follows.
    //! @param p_position Measured position (@c Radians or @c Length).
    //! @param p_velocity Measured speed (@c AngularVelocity or
    //!   @c LinearVelocity).
    // -------------------------------------------------------------------------
    template <class Position>
    void measureJoint(JointHandle<Position> p_joint,
                      Position p_position,
                      VelocityOf<Position> p_velocity)
    {
        JointSet& joints = m_robot.m_joints;
        joints.measure(
            joints.idOf(p_joint), p_position.value(), p_velocity.value());
    }

    // -------------------------------------------------------------------------
    //! Writes what the vacuum sensor of a suction cup reads: is something
    //! held? In simulation the grasp model calls it. When the vacuum is
    //! lost, the cup forgets the name of what it held.
    //! @param p_gripper Cup of this robot.
    //! @param p_holding True when an object is held.
    // -------------------------------------------------------------------------
    void measureHolding(VacuumGripper& p_gripper, bool p_holding)
    {
        p_gripper.measureHolding(p_holding);
    }

    // -------------------------------------------------------------------------
    //! Puts the base of a robot carried by another (@c RoboticCell::mount)
    //! where its carrier holds it, and updates the poses of its links. The
    //! team calls it after the measures of each step; allocates nothing.
    //! @param p_true Where the carrier really holds the base.
    //! @param p_estimate Where the carrier thinks it holds it; used with
    //!   @ref LocalizationFidelity::Plugin.
    // -------------------------------------------------------------------------
    void placeOnCarrier(BaseState const& p_true, BaseState const& p_estimate)
    {
        measureBase(p_true);
        estimateBase(p_estimate);
        m_robot.updateKinematics();
    }

    // -------------------------------------------------------------------------
    //! Set the robot world name, such as left_arm. This distinguishes robots
    //! built from the same model; see @ref Robot::id.
    //! @param p_id Entity id of the world file.
    // -------------------------------------------------------------------------
    void setId(std::string p_id)
    {
        m_robot.m_id = std::move(p_id);
    }

    // -------------------------------------------------------------------------
    //! @return The tool mounted on the robot, as given to the constructor
    //!   (no URDF when there is none).
    // -------------------------------------------------------------------------
    [[nodiscard]] ToolMount const& toolMount() const
    {
        return m_tool;
    }

    // -------------------------------------------------------------------------
    //! Runs a single robot through @ref read: @ref secure, @ref write, the
    //! physics of its backend, @ref read. Call @ref sense next unless the
    //! period was invalid.
    //!
    //! When: a program with one robot and a drawn world (@c RobotScene)
    //! updates the world between the joint measurements and the sensor
    //! samples, so that a sensor sees the robot where it is now. Without a
    //! world, call @ref step.
    // -------------------------------------------------------------------------
    StepStatus move(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! First part of @ref step: puts failed devices in a safe state. With
    //! shared physics, do the parts for every robot:
    //!
    //! @code
    //! for (auto* r : robots) { r->secure(); r->write(dt); }
    //! physics.advance(dt);                  // once for every robot
    //! for (auto* r : robots) { r->read(dt); r->sense(); }
    //! @endcode
    // -------------------------------------------------------------------------
    void secure();

    // -------------------------------------------------------------------------
    //! Second part of @ref step: the backend sends the commands of the
    //! period (@ref RobotBackend::write). The last door before the motors: it
    //! sends nothing for a robot that is not active, the position to hold after
    //! a lost link, and @ref RobotBackend::standBy when there is none.
    //! @param p_dt Duration of the period.
    // -------------------------------------------------------------------------
    void write(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Third part of @ref step, after the physics: the backend writes the
    //! measures (@ref RobotBackend::read), then the runtime reads its health
    //! and its clock: the time of the backend when it has one, otherwise
    //! the clock plus @p p_dt. Updates the link poses.
    //! @param p_dt Duration of the period.
    // -------------------------------------------------------------------------
    void read(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Last part of @ref step: reads the sensors. A sensor whose
    //! resource failed gives no reading (see @ref secure).
    // -------------------------------------------------------------------------
    void sense();

    // -------------------------------------------------------------------------
    //! Raises on a real robot that is active: a joint cannot jump.
    //! @param p_what The method called, for the message.
    // -------------------------------------------------------------------------
    void refuseWhileMoving(char const* p_what) const
    {
        if (m_stage == Stage::ACTIVE && !m_simulated)
        {
            raise<std::logic_error>(
                std::string("RobotRuntime::") + p_what + ": robot '" +
                m_robot.id() +
                "' is real and active: it would jump. Ask for a move");
        }
    }

    // -------------------------------------------------------------------------
    //! @ref setStartPose of a robot that may be placed.
    // -------------------------------------------------------------------------
    void placeBase(Pose const& p_pose);

    // -------------------------------------------------------------------------
    //! @ref reset of a robot that may be placed.
    // -------------------------------------------------------------------------
    void restart();

    // -------------------------------------------------------------------------
    //! Raises when the devices are fixed (the runtime is prepared).
    //! @param p_what The method called, for the message.
    // -------------------------------------------------------------------------
    void requireConfigured(char const* p_what) const
    {
        if (m_stage != Stage::CONFIGURED)
        {
            raise<std::logic_error>(std::string("RobotRuntime::") + p_what +
                                    ": the devices of robot '" +
                                    m_robot.id() +
                                    "' are fixed once it is prepared");
        }
    }

    // -------------------------------------------------------------------------
    //! @ref hold once its names are checked: every name is a joint of the
    //! right kind.
    // -------------------------------------------------------------------------
    void holdPosture(JointPosture const& p_posture);

    // -------------------------------------------------------------------------
    //! @ref cleanup of a runtime that is not active.
    // -------------------------------------------------------------------------
    void release();

    // -------------------------------------------------------------------------
    //! @ref connect of a runtime still configured.
    // -------------------------------------------------------------------------
    void plug(std::unique_ptr<RobotBackend> p_backend);

    // -------------------------------------------------------------------------
    //! Reads where a real robot is, and makes it hold this position. Without
    //! it, the first command would be the home position: a jump, when a person
    //! moved the arm while it was off.
    //! @return What is wrong: the link, or what @ref holdWhereItIs says.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> synchronize();

    // -------------------------------------------------------------------------
    //! Every joint holds the position just measured. The same rule for a start
    //! and for an agreement after a loss.
    //! @return Which joint was not measured, has no valid position, or is
    //!   outside its limits.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> holdWhereItIs();

    // -------------------------------------------------------------------------
    //! Compares the machine with the model, the calibration and, for a robot
    //! that is active, with the machine that started.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> checkIdentity();

    // -------------------------------------------------------------------------
    //! Reads the health of the backend: fails the actuator resources when
    //! it is lost. When it is back, restores them for a simulator, or waits for
    //! @ref acknowledge.
    // -------------------------------------------------------------------------
    void checkHealth();

    // -------------------------------------------------------------------------
    //! The link of a real robot is lost: remembers where its joints were.
    // -------------------------------------------------------------------------
    void loseLink();

    // -------------------------------------------------------------------------
    //! Changes the state, and fails or restores the actuators.
    //! @param p_link @c UP or @c LOST.
    // -------------------------------------------------------------------------
    void setLink(Link p_link);

    // -------------------------------------------------------------------------
    //! Reads the motors in fault (@ref RobotIo::measureFault): fails the
    //! actuator of each one, restores it when they all work again.
    // -------------------------------------------------------------------------
    void checkMotors();

    // -------------------------------------------------------------------------
    //! After a backend call: applies the base the backend measured, if any
    //! (the localization decides what the skills read).
    // -------------------------------------------------------------------------
    void takeMeasuredBase();

private:

    //! A cell made this robot and steps it.
    bool m_in_cell;
    //! The robot that the skills get.
    Robot m_robot;
    //! Tool mounted on the robot (no URDF when none).
    ToolMount m_tool;
    //! Backend moving the robot, or null.
    std::unique_ptr<RobotBackend> m_backend;
    //! The same backend seen as a simulated world, or null (hardware).
    PhysicsWorld* m_physics = nullptr;
    //! No real machine moves (@ref isSimulated).
    bool m_simulated = true;
    //! Health of the backend after the last step.
    RobotBackend::Health m_health;
    //! Except when it is @c UP, the actuators have a fault of
    //! @ref FaultCause::LINK.
    Link m_link = Link::UP;
    //! An @ref acknowledge was refused, and none has succeeded since: no target
    //! goes out, even when the link is lost and back again.
    bool m_unchecked = false;
    //! The machine that started: another one after a loss is refused.
    RobotBackend::Identity m_machine;
    //! What a real machine must have to start.
    HardwareProfile m_hardware;
    //! Of this machine; none for a robot whose encoders have no error.
    std::optional<Calibration> m_calibration;
    //! Where the joints are held while the link is not @c UP: no command of
    //! the program goes out.
    std::vector<double> m_held;
    //! A motor is in fault: its actuator has a fault of @ref FaultCause::MOTOR
    //! until the backend says that it works.
    bool m_motor_fault = false;
    //! Acceleration, jerk and tracking error measured after each step.
    MotionMonitor m_motion_monitor;
    //! True base, written by the backend (the simulator side reads it).
    BaseState m_true_base;
    //! Base pose restored by @ref reset.
    Pose m_start;
    //! Robot clock (see @ref time).
    Seconds m_time{};
    //! Where the estimated base comes from.
    LocalizationFidelity m_localization = LocalizationFidelity::Truth;
    //! Where the runtime is in its life.
    Stage m_stage = Stage::CONFIGURED;

    //! What the backend sees of this robot: a view on the arrays of the
    //! joints and on the true base (see @ref RobotIo), made by @ref connect.
    std::optional<RobotIo> m_io;
};

} // namespace robotik
