// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotSetup.hpp
//! What a robot has besides its model, as data: its posture at the start, the
//! acceleration of its joints and its actuators.
//!
//! The simulator reads this from a world file. The program of a robot in
//! service has it compiled, written by @c robotik-gen from the same file, or
//! by you. Both give it to @ref robotik::configure: a robot thus gets the same
//! devices in the two cases, and a new kind of actuator is added in this file
//! alone (its type, its word, its device), beside the reader of its keys.
//!
//! @par Contract
//! - Promises: plain data, and free functions that apply it.
//! - Expects: the names of the joints are those of the model. A program calls
//!   @ref robotik::configure before @c RoboticCell::activate.
//! - Errors: a description that does not fit the robot is a @ref Result, and
//!   the robot is unchanged: everything is checked before the first change.
//! - Not real time: it allocates. The control cycle comes after it.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/Hardware.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! An actuator of a robot or a tool, as data: its name, and the description of
//! its kind. Each kind has its own fields: a speaker has no joint, and a
//! mobile base without wheels does not compile.
//!
//! In a world file:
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
    //! Describes a @ref robotik::JointGroup.
    struct JointGroup
    {
        //! Its word in a world file (@c type:).
        static constexpr char const* WORD = "joint_group";
        //! Joints of the group; empty: every joint of the robot.
        std::vector<std::string> joints{};
    };

    //! Describes a @ref robotik::Motor.
    struct Motor
    {
        //! Its word in a world file.
        static constexpr char const* WORD = "motor";
        //! The joint that it turns.
        std::string joint{};
    };

    //! Describes a @ref robotik::VacuumGripper.
    struct Vacuum
    {
        //! Its word in a world file.
        static constexpr char const* WORD = "vacuum";
        //! Link that carries the cup; empty: the work frame of the robot.
        std::string link{};
        //! Distance from the flange to the tip of the cup.
        Length length{ 0.0 };
    };

    //! Describes a @ref robotik::Speaker.
    struct Speaker
    {
        //! Its word in a world file.
        static constexpr char const* WORD = "speaker";
    };

    //! Describes a @ref robotik::MobileBase.
    struct MobileBase
    {
        //! Its word in a world file.
        static constexpr char const* WORD = "mobile_base";
        //! Its wheels.
        WheelLayout wheels;
        //! The joint of each wheel, in the order of @ref wheels.
        std::vector<std::string> joints{};
        //! Highest speeds of the base.
        robotik::MobileBase::Limits limits{};
    };

    //! Actuator name, also its resource name.
    std::string name{};
    //! What it is; a group of every joint by default.
    std::variant<JointGroup, Motor, Vacuum, Speaker, MobileBase> kind{};
};

// ----------------------------------------------------------------------------
//! @return The word of an actuator in a world file: @c "joint_group".
// ----------------------------------------------------------------------------
[[nodiscard]] inline char const* typeOf(ActuatorDesc const& p_actuator)
{
    return std::visit([](auto const& p_kind) noexcept { return p_kind.WORD; },
                      p_actuator.kind);
}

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

// ----------------------------------------------------------------------------
//! Adds a sensor to a robot that is not prepared yet. On a real robot, give it
//! then its source: what reads the device (@c setSource of each sensor).
//! @param p_robot The robot.
//! @param p_sensor What to add; its name is free.
//! @throws std::invalid_argument, std::logic_error as
//!   @ref RobotRuntime::addSensor.
// ----------------------------------------------------------------------------
inline void addSensor(RobotRuntime& p_robot, SensorDesc const& p_sensor)
{
    switch (p_sensor.type)
    {
        case SensorDesc::Type::Camera:
            p_robot.addSensor<Camera>(p_sensor.name, p_sensor.camera);
            return;
        case SensorDesc::Type::Imu:
            p_robot.addSensor<Imu>(p_sensor.name, p_sensor.imu);
            return;
        case SensorDesc::Type::Range:
            p_robot.addSensor<RangeScanner>(p_sensor.name, p_sensor.range);
            return;
        case SensorDesc::Type::ForceTorque:
            p_robot.addSensor<ForceTorqueSensor>(p_sensor.name,
                                                 p_sensor.force_torque);
            return;
        case SensorDesc::Type::Microphone:
            p_robot.addSensor<Microphone>(p_sensor.name, p_sensor.microphone);
            return;
    }
}

// ----------------------------------------------------------------------------
//! @return The link that carries a sensor; empty for the base, or for a
//!   microphone.
// ----------------------------------------------------------------------------
[[nodiscard]] inline std::string linkOf(SensorDesc const& p_sensor)
{
    switch (p_sensor.type)
    {
        case SensorDesc::Type::Camera:
            return p_sensor.camera.parent;
        case SensorDesc::Type::Imu:
            return p_sensor.imu.parent;
        case SensorDesc::Type::Range:
            return p_sensor.range.parent;
        case SensorDesc::Type::ForceTorque:
            return p_sensor.force_torque.link;
        case SensorDesc::Type::Microphone:
            break;
    }
    return {};
}

// ****************************************************************************
//! What a robot has besides its model.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::RobotSetup setup;
//! setup.home.set("joint2", 0.3_rad);
//! setup.actuators.push_back({ .name = "arm" }); // every joint, one name
//! setup.actuators.push_back(
//!     { "gripper", robotik::ActuatorDesc::Vacuum{ .link = "tool_tip" } });
//! robotik::RobotRuntime& robot = team.addRobot("arm", "arm.urdf");
//! ROBOTIK_TRY(robotik::configure(robot, setup));
//! @endcode
// ****************************************************************************
struct RobotSetup
{
    //! Its posture at the start; empty: the robot stays where its model is.
    JointPosture home{};
    //! The largest acceleration and jerk of its joints.
    JointRateLimits joint_rates{};
    //! Its actuators, in the order of its resources.
    std::vector<ActuatorDesc> actuators{};
    //! Names for several of its actuators (@ref ResourceManager::addGroup):
    //! @c { "both_arms", { "left_arm", "right_arm" } }.
    std::vector<ResourceGroup> groups{};
    //! Its sensors.
    std::vector<SensorDesc> sensors{};
    //! Its motors, and what a real machine must have.
    HardwareProfile hardware{};
};

// ----------------------------------------------------------------------------
//! Tells whether a robot can take a setup, and changes nothing.
//! @param p_robot The robot.
//! @param p_setup What it would get.
//! @return Nothing, or the first reason why not: the robot is already prepared
//!   or active, a joint or a link that the model does not have, a joint given
//!   in the wrong unit, a limit that is not positive, a name that is empty or
//!   used twice, a group with a member that is no actuator, two motors with
//!   one number or on one joint.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> checkSetup(RobotRuntime const& p_robot,
                                      RobotSetup const& p_setup);

// ----------------------------------------------------------------------------
//! Gives a robot its posture, the limits of its joints, its actuators, its
//! sensors and its hardware profile: all of them, or nothing.
//!
//! Call it again to add devices, a tool for example: a setup without posture
//! adds its actuators to those of the robot.
//! @param p_robot The robot, not prepared nor active yet
//!   (@ref RobotRuntime::prepare).
//! @param p_setup What it has.
//! @return Nothing, or why the setup does not fit (@ref checkSetup). The robot
//!   and its backend are then unchanged.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Result<void> configure(RobotRuntime& p_robot,
                                            RobotSetup const& p_setup)
{
    ROBOTIK_TRY(checkSetup(p_robot, p_setup));

    // Without a posture too: a joint that nobody holds has no torque.
    p_robot.hold(p_setup.home);
    JointSet& joints = p_robot.robot().joints();
    for (auto const& [name, rates] : p_setup.joint_rates.angles)
    {
        joints.setRateLimits(
            joints.requireRevolute(name), rates.acceleration, rates.jerk);
    }
    for (auto const& [name, rates] : p_setup.joint_rates.lengths)
    {
        joints.setRateLimits(
            joints.requirePrismatic(name), rates.acceleration, rates.jerk);
    }

    // One function per kind: a new kind of actuator without its function does
    // not compile.
    struct Add
    {
        RobotRuntime& robot;
        std::string const& name;

        void operator()(ActuatorDesc::JointGroup const& p_group) const
        {
            robot.addActuator<JointGroup>(name, p_group.joints);
        }
        void operator()(ActuatorDesc::Motor const& p_motor) const
        {
            robot.addActuator<Motor>(name, p_motor.joint);
        }
        void operator()(ActuatorDesc::Vacuum const& p_cup) const
        {
            robot.addActuator<VacuumGripper>(name, p_cup.link, p_cup.length);
        }
        void operator()(ActuatorDesc::Speaker const& /*p_speaker*/) const
        {
            robot.addActuator<Speaker>(name);
        }
        void operator()(ActuatorDesc::MobileBase const& p_base) const
        {
            robot.addActuator<MobileBase>(
                name, p_base.wheels, p_base.joints, p_base.limits);
        }
    };
    for (ActuatorDesc const& actuator : p_setup.actuators)
    {
        std::visit(Add{ p_robot, actuator.name }, actuator.kind);
    }
    for (SensorDesc const& sensor : p_setup.sensors)
    {
        addSensor(p_robot, sensor);
    }
    HardwareProfile const& hardware = p_setup.hardware;
    if (!hardware.motors.empty() || !hardware.revision.empty() ||
        hardware.needs_serial || hardware.needs_calibration ||
        hardware.needs_motors)
    {
        p_robot.setHardware(hardware);
    }
    std::string const& id = p_robot.robot().id();
    for (ResourceGroup const& group : p_setup.groups)
    {
        ResourceGroup full{ resourceName(id, group.name), {} };
        for (std::string const& member : group.members)
        {
            full.members.push_back(resourceName(id, member));
        }
        ROBOTIK_TRY(p_robot.resources().addGroup(full));
    }
    return success();
}

} // namespace robotik
