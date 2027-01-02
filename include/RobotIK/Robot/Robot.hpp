// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Robot.hpp
//! Gives a skill access to one robot: its joint measurements, sensors, devices
//! and movement commands.
//!
//! A skill gets a @ref robotik::Robot: it reads the joints and the sensors and
//! sends commands, nothing more. The program that runs the robot owns a
//! @ref robotik::RobotRuntime (RobotRuntime.hpp), which owns the
//! @ref robotik::Robot and lends it to the skills. The runtime alone holds
//! the backend, the physics and the true base, and the simulator draws the
//! robot apart (@c RobotScene); the @ref robotik::Robot does not even store
//! them. So a skill cannot step the
//! world nor read its truth, and the same skill drives a simulated arm or a
//! real one (see doc/reference/glossary.md: "Backend").
//!
//! @par Contract
//! - Promises: a skill sees the same @ref robotik::Robot API in simulation and
//!   on a real robot; only the @ref robotik::RobotBackend of the runtime
//!   changes. The sensors are read only from here.
//! - Expects: one @ref robotik::RobotRuntime::step per control period; names of
//!   joints and frames that exist in the URDF.
//! - Errors: an unknown joint or frame name is a programming error and throws
//!   @c std::invalid_argument. Opening a robot from a file is done by
//!   @ref robotik::RobotScene::open, which returns a @c Result.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Devices.hpp"
#include "RobotIK/Robot/Fidelity.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace robotik
{

//! Sensors of a robot (the runtime adds them).
using SensorSet = DeviceSet<Sensor>;
//! Actuators of a robot (the runtime adds them).
using ActuatorSet = DeviceSet<Actuator>;

// ****************************************************************************
//! Robot API used by skills: read the joints and the sensors, send
//! commands, compute the kinematics.
//!
//! A skill can read measurements and send commands. It cannot advance time,
//! replace the physics or read actual simulated positions. Robot stores no
//! world, motor driver, world object or actual base position. Sensors and
//! geometry calculations are read-only through this API. Create a @ref
//! RobotRuntime or use @ref robotik::RobotScene::open. The runtime owns
//! this Robot and provides it through @ref RobotRuntime::robot. Skills receive
//! it through @ref RobotContext.
//!
//! Why owned and not a base class: the runtime is not a kind of robot, it
//! runs one. Owning the @ref Robot keeps the truth out of its storage, and a
//! skill cannot cast its @ref Robot to the runtime.
//!
//! The kinematics (@ref requireFramePose, @ref inverseKinematics) use Pinocchio on
//! the measured joints, not the true pose of the simulator, so they are
//! right on a real robot too. Poses are in the base frame of the robot,
//! except @ref requireWorldPose. A joint or frame name that the URDF does not have
//! throws @c std::invalid_argument: it is a mistake in the code. In a hot
//! loop, find a handle once (@ref JointSet::requireRevolute, @ref requireLink) instead
//! of a name at each step.
//!
//! @code
//! robotik::Robot& robot = p_context.robot;
//! robotik::Pose const tool = robot.requireFramePose(robot.tool());     // base frame
//! robotik::Pose const in_world = robot.requireWorldPose(robot.tool()); // world frame
//! if (auto const q = robot.inverseKinematics(robot.tool(), goal))
//!     for (robotik::JointId id = 0; id < q->size(); ++id)
//!         robot.joints().moveTo(id, (*q)[id]);
//! @endcode
// ****************************************************************************
class Robot final: private compages::NotCopiable
{
    // The runtime builds the robot, writes what is measured, adds devices.
    friend class RobotRuntime;

public:

    // ************************************************************************
    //! The robot description that stays fixed after loading: its name, model
    //! file, work reference and moving joints. Joint order follows @ref
    //! JointId.
    //!
    //! It is the "model" half of the model and state split of Pinocchio:
    //! the @ref Robot holds the state (measured joints, base) and its
    //! model. Code that keeps data for later (a taught waypoint, a saved
    //! posture) can say for which joints it was made, and check it.
    //!
    //! Guarantees: the runtime writes it once, when it loads the robot;
    //! @ref joints, @ref q_indices and @ref v_indices have one entry per
    //! joint. Limits: a tool is given when the robot is built, so the model
    //! stays the same for the whole life of the robot.
    //!
    //! @code
    //! robotik::Robot::Model const& model = robot.model();
    //! std::cout << model.name << " has " << model.joints.size() << " joints\n";
    //! @endcode
    // ************************************************************************
    struct Model
    {
        //! Name in the robot model file, from @c <robot name="...">.
        std::string name;
        //! Robot model file; empty when the program holds the model.
        std::filesystem::path urdf;
        //! The model itself (@ref Urdf::text).
        std::string urdf_text;
        //! Model file for the tool mounted on the robot wrist; empty for no
        //! tool.
        std::filesystem::path tool_urdf;
        //! Work frame: @c tcp when a tool is mounted, otherwise @c tool0,
        //! @c end_effector, or the last moving link.
        std::string tool;
        //! Names of the moving joints, in the order of their @ref JointId.
        std::vector<std::string> joints;
        //! Child link of each moving joint, in the order of @ref joints.
        std::vector<std::string> links;
        //! Pinocchio q index of each joint (-1 when not modeled).
        std::vector<int> q_indices;
        //! Pinocchio v index of each joint (-1 when not modeled).
        std::vector<int> v_indices;
    };

    ~Robot();

    // -------------------------------------------------------------------------
    //! Pose of a link in the world frame, with no search by name.
    //! @param p_link Link found by @ref requireLink on this robot.
    //! @return The pose.
    //! @throws std::logic_error if @p_link comes from another robot or was
    //!   never found (a mistake in the code, see @ref LinkRef).
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose worldPose(LinkRef const& p_link) const
    {
        checkLink(p_link);
        return poseFrom(m_base, p_link);
    }

    // -------------------------------------------------------------------------
    //! Pose of a link in the robot base frame (measured joints), with no
    //! search by name: for code that reads it at every step.
    //! @param p_link Link found by @ref requireLink on this robot; the base
    //!   gives the identity.
    //! @return The pose.
    //! @throws std::logic_error if @p_link comes from another robot or was
    //!   never found (a mistake in the code, see @ref LinkRef).
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(LinkRef const& p_link) const
    {
        checkLink(p_link);
        return poseFrom(BaseState{}, p_link);
    }

    // -------------------------------------------------------------------------
    //! Predicts where a link would be with some joints elsewhere. Nothing moves,
    //! and nothing is allocated: for a check at each step. A generated class
    //! calls it with its posture (@c View::poseAt).
    //! @param p_link Link found on this robot.
    //! @param p_joints The joints that are elsewhere; the others stay where they
    //!   are measured.
    //! @param p_positions Their positions (rad or m), in the same order.
    //! @return The pose in the base of the robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose framePose(LinkRef const& p_link,
                                 std::span<JointId const> p_joints,
                                 std::span<double const> p_positions) const
    {
        checkLink(p_link);
        return p_link.m_frame == LinkRef::BASE
                   ? Pose{}
                   : m_kinematics.framePose(p_link.m_frame,
                                            m_model.q_indices,
                                            p_joints,
                                            p_positions);
    }

    // -------------------------------------------------------------------------
    //! Pose of a link in the robot base frame (measured joints).
    //! @param p_frame Link name.
    //! @return The pose.
    //! @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame) const
    {
        return m_kinematics.requireFramePose(p_frame);
    }

    // -------------------------------------------------------------------------
    //! Pose of a link in the world frame (estimated @ref base times
    //! @ref requireFramePose).
    //! @param p_frame Link name; empty for the base itself.
    //! @return The pose.
    //! @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireWorldPose(std::string const& p_frame) const
    {
        return p_frame.empty() ? m_base.pose
                               : m_base.pose * requireFramePose(p_frame);
    }

    // -------------------------------------------------------------------------
    //! Finds a link once, for code that reads its pose at every step (see
    //! @ref LinkRef).
    //! @param p_name Link name; empty for the robot base.
    //! @return The handles of the link.
    //! @throws std::invalid_argument if the frame is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] LinkRef requireLink(std::string const& p_name) const
    {
        std::optional<LinkRef> const link = findLink(p_name);
        if (!link)
        {
            raise<std::invalid_argument>("Unknown Pinocchio frame: " + p_name);
        }
        return *link;
    }

    // -------------------------------------------------------------------------
    //! Finds a link whose name may be missing (a name read in a file).
    //! @param p_name Link name; empty for the robot base.
    //! @return The handles of the link, or nothing.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<LinkRef>
    findLink(std::string const& p_name) const
    {
        if (p_name.empty())
        {
            return LinkRef{ m_serial, LinkRef::BASE };
        }
        if (!m_kinematics.hasFrame(p_name))
        {
            return std::nullopt;
        }
        return LinkRef{ m_serial, m_kinematics.frameId(p_name) };
    }

    // -------------------------------------------------------------------------
    //! Lists the joints between the base and a link: those that move it.
    //! A move of the link drives these joints only, so a gripper keeps the
    //! command of its own skill.
    //! @param p_frame Link or frame name.
    //! @return Joints in ascending @ref JointId; empty for the base.
    //! @throws std::invalid_argument for an unknown frame.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<JointId>
    requireChainJoints(std::string const& p_frame) const
    {
        return chainJoints(m_kinematics.requireFrame(p_frame));
    }

    //! @ref requireChainJoints with a frame index from
    //! @c Kinematics::frameId.
    [[nodiscard]] std::vector<JointId> chainJoints(std::size_t p_frame) const;

    // -------------------------------------------------------------------------
    //! Finds the joint values that put a link at a pose (inverse
    //! kinematics), starting from the measured joints. The robot does not
    //! move: give the result to @ref JointSet::moveTo.
    //! @param p_frame Link to place.
    //! @param p_target Pose wanted, in the robot base frame.
    //! @param p_goal The whole pose, or only its position or orientation
    //!   (a link with fewer than six joints above it).
    //! @return Joint positions indexed by @ref JointId in the SI unit of each
    //!   joint, or nothing if the solver does not converge.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<std::vector<double>>
    inverseKinematics(std::string const& p_frame,
                      Pose const& p_target,
                      IkGoal p_goal = IkGoal::Whole) const;

    // -------------------------------------------------------------------------
    //! Finds the joint values that put a link at a pose, starting from a
    //! chosen posture instead of the measured joints. The solver goes to the solution closest to
    //! @p_seed: give the posture of a taught waypoint (elbow up) to keep
    //! its shape.
    //! @param p_frame Link to place.
    //! @param p_target Pose wanted, in the robot base frame.
    //! @param p_seed Start of the search; a joint it does not name starts
    //!   where it is measured, a name that is not a joint is ignored.
    //! @param p_goal The whole pose, or only its position or orientation.
    //! @return Joint positions indexed by @ref JointId, or nothing if the
    //!   solver does not converge.
    //! @throws std::invalid_argument when a joint of @p_seed has the wrong unit
    //!   (an angle for a joint that slides).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<std::vector<double>>
    inverseKinematics(std::string const& p_frame,
                      Pose const& p_target,
                      JointPosture const& p_seed,
                      IkGoal p_goal = IkGoal::Whole) const
    {
        Result<std::vector<double>> const seed = configurationAt(p_seed, false);
        if (!seed)
        {
            raise<std::invalid_argument>(seed.error());
        }
        return solveFrom(p_frame, p_target, seed.value(), p_goal);
    }

    //! @copydoc inverseKinematics(std::string const&, Pose const&, JointPosture const&, IkGoal) const
    //! @throws std::logic_error when the link was found on another robot.
    [[nodiscard]] std::optional<std::vector<double>>
    inverseKinematics(LinkRef const& p_link,
                      Pose const& p_target,
                      JointPosture const& p_seed,
                      IkGoal p_goal = IkGoal::Whole) const
    {
        checkLink(p_link);
        Result<std::vector<double>> const seed = configurationAt(p_seed, false);
        if (!seed)
        {
            raise<std::invalid_argument>(seed.error());
        }
        std::vector<double> q(m_kinematics.countQ());
        if (p_link.m_frame == LinkRef::BASE ||
            !m_kinematics.solveIK(
                p_link.m_frame, p_target, seed.value(), q, p_goal))
        {
            return std::nullopt;
        }
        return jointsOf(q);
    }

    // -------------------------------------------------------------------------
    //! Forward kinematics at a posture, not at the measured joints: where a
    //! link would be (a waypoint not reached yet). The robot does not move.
    //! @param p_frame Link name.
    //! @param p_posture Joint values; a joint it does not name keeps its
    //!   measured value.
    //! @return The pose in the robot base frame.
    //! @throws std::invalid_argument if the frame or a joint of @p_posture
    //!   is unknown, or when a joint has the wrong unit (an angle for a joint
    //!   that slides).
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose requireFramePose(std::string const& p_frame,
                                        JointPosture const& p_posture) const
    {
        std::size_t const frame = m_kinematics.requireFrame(p_frame);
        Result<std::vector<double>> const q = configurationAt(p_posture, true);
        if (!q)
        {
            raise<std::invalid_argument>(q.error());
        }
        return m_kinematics.framePose(frame, q.value());
    }

    // -------------------------------------------------------------------------
    //! @return The joints: state, commands and limits.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointSet& joints()
    {
        return m_joints;
    }

    // -------------------------------------------------------------------------
    //! @copydoc joints()
    // -------------------------------------------------------------------------
    [[nodiscard]] JointSet const& joints() const
    {
        return m_joints;
    }

    // -------------------------------------------------------------------------
    //! Finds a sensor named in C++: a skill or a scenario logic keeps the
    //! result, found once (the devices of a robot do not move in memory).
    //! @code
    //! auto const& camera =
    //!     cell.requireRobot("left").requireSensor<robotik::Camera>("wrist_camera");
    //! @endcode
    //! @tparam T Sensor type (@ref Camera, @ref Imu, ...).
    //! @param p_name Name of the sensor on this robot (@c wrist_camera).
    //! @return The sensor, read only.
    //! @throws std::invalid_argument when the robot has no sensor of this
    //!   name and type (a mistake in the code).
    // -------------------------------------------------------------------------
    template <std::derived_from<Sensor> T>
    [[nodiscard]] T const& requireSensor(std::string_view p_name) const
    {
        T const* const found = findSensor<T>(p_name);
        if (found == nullptr)
        {
            raise<std::invalid_argument>(
                "Robot '" + m_id + "' has no sensor '" + std::string(p_name) +
                "' of this type");
        }
        return *found;
    }

    // -------------------------------------------------------------------------
    //! Finds a sensor whose name was read in a file, or which may be
    //! missing (a robot without camera).
    //! @param p_name Name of the sensor on this robot.
    //! @return The sensor, or null when absent or of another type.
    // -------------------------------------------------------------------------
    template <std::derived_from<Sensor> T>
    [[nodiscard]] T const* findSensor(std::string_view p_name) const
    {
        return m_sensors.template find<T>(p_name);
    }

    // -------------------------------------------------------------------------
    //! Finds an actuator named in C++ (see @ref requireSensor).
    //! @code
    //! auto& arm = robot.requireActuator<robotik::JointGroup>("arm");
    //! @endcode
    //! @tparam T Actuator type (@ref JointGroup, @ref VacuumGripper, ...).
    //! @param p_name Name of the actuator on this robot (@c arm).
    //! @return The actuator.
    //! @throws std::invalid_argument when the robot has no actuator of this
    //!   name and type.
    // -------------------------------------------------------------------------
    template <std::derived_from<Actuator> T>
    [[nodiscard]] T& requireActuator(std::string_view p_name)
    {
        return const_cast<T&>(
            std::as_const(*this).template requireActuator<T>(p_name));
    }

    //! @copydoc requireActuator(std::string_view)
    template <std::derived_from<Actuator> T>
    [[nodiscard]] T const& requireActuator(std::string_view p_name) const
    {
        T const* const found = findActuator<T>(p_name);
        if (found == nullptr)
        {
            raise<std::invalid_argument>(
                "Robot '" + m_id + "' has no actuator '" + std::string(p_name) +
                "' of this type");
        }
        return *found;
    }

    // -------------------------------------------------------------------------
    //! Finds an actuator whose name was read in a file, or which may be
    //! missing.
    //! @param p_name Name of the actuator on this robot.
    //! @return The actuator, or null when absent or of another type.
    // -------------------------------------------------------------------------
    template <std::derived_from<Actuator> T>
    [[nodiscard]] T* findActuator(std::string_view p_name)
    {
        return m_actuators.template find<T>(p_name);
    }

    //! @copydoc findActuator(std::string_view)
    template <std::derived_from<Actuator> T>
    [[nodiscard]] T const* findActuator(std::string_view p_name) const
    {
        return m_actuators.template find<T>(p_name);
    }

    // -------------------------------------------------------------------------
    //! @return The sensors, read only: a skill reads them, it cannot change
    //!   their source, their noise seed nor their reading (the runtime
    //!   does, @ref RobotRuntime::sensors). A command to a sensor
    //!   (trigger a capture, pan a camera) is an actuator.
    // -------------------------------------------------------------------------
    [[nodiscard]] SensorSet const& sensors() const
    {
        return m_sensors;
    }

    // -------------------------------------------------------------------------
    //! @return The actuators: a skill commands them (to add one: @ref
    //!   RobotRuntime::addActuator).
    // -------------------------------------------------------------------------
    [[nodiscard]] ActuatorSet& actuators()
    {
        return m_actuators;
    }

    // -------------------------------------------------------------------------
    //! @copydoc actuators()
    // -------------------------------------------------------------------------
    [[nodiscard]] ActuatorSet const& actuators() const
    {
        return m_actuators;
    }

    // -------------------------------------------------------------------------
    //! @return The resources of the robot, read only; shared with the other
    //!   robots of a world. The scheduler reserves them; faults and devices
    //!   change them through @ref RobotRuntime::resources.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceManager const& resources() const
    {
        return *m_resources;
    }

    // -------------------------------------------------------------------------
    //! @return The estimated base pose and velocity in the world (see @ref
    //!   LocalizationFidelity): the true base with @c localization: @c truth,
    //!   what the localization of the plugin wrote otherwise. A robot bolted
    //!   to a table keeps its start pose.
    // -------------------------------------------------------------------------
    [[nodiscard]] BaseState const& base() const
    {
        return m_base;
    }

    // -------------------------------------------------------------------------
    //! @return The geometry of the robot (Pinocchio), read only: for the
    //!   joint indexes and the links that the methods above do not give.
    // -------------------------------------------------------------------------
    [[nodiscard]] Kinematics const& kinematics() const
    {
        return m_kinematics;
    }

    // -------------------------------------------------------------------------
    //! @return The fixed robot description: name, model file, work reference
    //! and joint names.
    // -------------------------------------------------------------------------
    [[nodiscard]] Model const& model() const
    {
        return m_model;
    }

    // -------------------------------------------------------------------------
    //! @return The model name. Two copies of the same model share it; see @ref
    //! id.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& name() const
    {
        return m_model.name;
    }

    // -------------------------------------------------------------------------
    //! @return The world id of this robot, such as left_arm. Before @ref
    //! RobotRuntime::setId, it is the model name. Copies of one model share its
    //! name, but have different world ids.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& id() const
    {
        return m_id;
    }

    // -------------------------------------------------------------------------
    //! @return The work frame: @c tcp when a tool is mounted, otherwise
    //!   @c tool0, @c end_effector, or the last moving link.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& tool() const
    {
        return m_model.tool;
    }

private:

    // -------------------------------------------------------------------------
    //! Builds the kinematics; @ref RobotRuntime then adds the joints and the
    //! model.
    //! @param p_urdf URDF of the robot.
    //! @param p_tool Tool mounted on the robot, or none.
    //! @param p_resources Shared with other robots, or null for its own.
    // -------------------------------------------------------------------------
    Robot(Urdf const& p_urdf,
          ToolMount const& p_tool,
          std::shared_ptr<ResourceManager> p_resources);

    // -------------------------------------------------------------------------
    //! Copies the measured joints to the kinematics.
    // -------------------------------------------------------------------------
    void updateKinematics();

    // -------------------------------------------------------------------------
    //! Kinematic configuration of the measured joints, with the joints of
    //! @p_posture set to their value. One search per joint checks its name and
    //! its unit: the kinematic model has numbers only, and would read 0.1 rad as
    //! 10 cm.
    //! @param p_posture Joints to change.
    //! @param p_all_known False to ignore a name that is not a joint.
    //! @return The configuration, or which joint is wrong.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::vector<double>>
    configurationAt(JointPosture const& p_posture, bool p_all_known) const;

    // -------------------------------------------------------------------------
    //! The search of @ref inverseKinematics from a kinematic configuration.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<std::vector<double>>
    solveFrom(std::string const& p_frame,
              Pose const& p_target,
              std::span<double const> p_seed,
              IkGoal p_goal) const;

    // -------------------------------------------------------------------------
    //! Raises when @p_link was not found on this robot: a mistake in the
    //! code, one integer compare.
    // -------------------------------------------------------------------------
    void checkLink(LinkRef const& p_link) const
    {
        if (p_link.m_robot != m_serial)
        {
            raise<std::logic_error>(
                "Robot '" + m_id +
                "': this LinkRef was not found on this robot (another robot, "
                "or never found): call requireLink on this robot");
        }
    }

    // -------------------------------------------------------------------------
    //! Joint targets indexed by @ref JointId from a configuration.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<double>
    jointsOf(std::span<double const> p_q) const;

    // -------------------------------------------------------------------------
    //! Pose of @p_link in the world from @p_base (estimated or true).
    //! @p_link is a link of this robot (see @ref checkLink).
    // -------------------------------------------------------------------------
    [[nodiscard]] Pose poseFrom(BaseState const& p_base,
                                LinkRef const& p_link) const;

    //! What does not change (written once by the runtime, when it knows
    //! the joints).
    Model m_model;
    //! Analytical model for FK and IK, on the measured joints.
    Kinematics m_kinematics;
    //! Id in the world.
    std::string m_id;
    //! Joints.
    JointSet m_joints;
    //! Resources, maybe shared with other robots.
    std::shared_ptr<ResourceManager> m_resources;
    //! Sensors.
    SensorSet m_sensors;
    //! Actuators.
    ActuatorSet m_actuators;
    //! Estimated base: what the skills read.
    BaseState m_base;
    //! Serial number, unique in the process: the owner of its @ref LinkRef.
    std::uint64_t m_serial;
};

} // namespace robotik
