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
//!   @ref robotik::configure before @c RobotTeam::activate.
//! - Errors: a description that does not fit the robot is a @ref Result, and
//!   the robot is unchanged: everything is checked before the first change.
//! - Not real time: it allocates. The control cycle comes after it.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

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
//! What a robot has besides its model.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::RobotSetup setup;
//! setup.home.angles["joint2"] = 0.3_rad;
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
};

// ----------------------------------------------------------------------------
//! Tells whether a robot can take a setup, and changes nothing.
//! @param p_robot The robot.
//! @param p_setup What it would get.
//! @return Nothing, or the first reason why not: the robot is already prepared
//!   or active, a joint or a link that the model does not have, a joint given
//!   in the wrong unit, a limit that is not positive, a name that is empty or
//!   used twice, a group with a member that is no actuator.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> checkSetup(RobotRuntime const& p_robot,
                                      RobotSetup const& p_setup);

// ----------------------------------------------------------------------------
//! Gives a robot its posture, the limits of its joints and its actuators: all
//! of them, or nothing.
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
    JointSet& joints = p_robot.robot().getJoints();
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
    std::string const& id = p_robot.robot().getId();
    for (ResourceGroup const& group : p_setup.groups)
    {
        ResourceGroup full{ resourceName(id, group.name), {} };
        for (std::string const& member : group.members)
        {
            full.members.push_back(resourceName(id, member));
        }
        ROBOTIK_TRY(p_robot.getResources().addGroup(full));
    }
    return success();
}

} // namespace robotik
