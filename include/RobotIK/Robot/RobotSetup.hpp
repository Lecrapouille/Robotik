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
//! - Errors: a joint that the model does not have, or a name used twice, is a
//!   mistake in the code (@ref robotik::raise).
//! - Not real time: it allocates. The control cycle comes after it.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! An actuator of a robot or a tool, as data; its name is also the name of
//! its resource. Only the fields of its type are read.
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
    std::string name{};
    //! Kind of actuator.
    Type type = Type::JointGroup;
    //! Joint group members (empty: all) or the motor joint.
    std::vector<std::string> joints{};
    //! Vacuum cup link (empty: the robot work frame).
    std::string link{};
    //! Flange to cup tip distance of a vacuum gripper.
    Length length{ 0.0 };
    //! Wheels of a mobile base, in the order of @ref joints.
    std::optional<WheelLayout> wheels{};
    //! Links of a mobile base that slide on the floor (a ball caster): with
    //! dynamic locomotion they get a low friction.
    std::vector<std::string> casters{};
    //! Highest speeds of a mobile base.
    MobileBase::Limits limits{};
};

// ----------------------------------------------------------------------------
//! @return The word of a type of actuator in a world file: @c "joint_group".
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr char const* toString(ActuatorDesc::Type p_type)
{
    switch (p_type)
    {
        case ActuatorDesc::Type::JointGroup:
            return "joint_group";
        case ActuatorDesc::Type::Motor:
            return "motor";
        case ActuatorDesc::Type::Vacuum:
            return "vacuum";
        case ActuatorDesc::Type::Speaker:
            return "speaker";
        case ActuatorDesc::Type::MobileBase:
            return "mobile_base";
    }
    return "";
}

// ----------------------------------------------------------------------------
//! Builds the actuator that a description asks for.
//!
//! Use it for one device more, a tool for example. @ref configure calls it for
//! each actuator of a @ref RobotSetup.
//! @param p_robot The robot that gets it, not active yet.
//! @param p_actuator Its description. A motor needs one joint, a mobile base
//!   needs its wheels.
//! @throws std::invalid_argument when a needed field is missing, or when the
//!   name is taken.
// ----------------------------------------------------------------------------
inline void addActuator(RobotRuntime& p_robot, ActuatorDesc const& p_actuator)
{
    auto const need = [&p_actuator](bool p_given, char const* p_what)
    {
        if (!p_given)
        {
            raise<std::invalid_argument>("actuator '" + p_actuator.name +
                                         "': a " + toString(p_actuator.type) +
                                         " needs " + p_what);
        }
    };
    switch (p_actuator.type)
    {
        case ActuatorDesc::Type::JointGroup:
            p_robot.addActuator<JointGroup>(p_actuator.name, p_actuator.joints);
            break;
        case ActuatorDesc::Type::Motor:
            need(p_actuator.joints.size() == 1U, "one joint");
            p_robot.addActuator<Motor>(p_actuator.name,
                                       p_actuator.joints.front());
            break;
        case ActuatorDesc::Type::Vacuum:
            p_robot.addActuator<VacuumGripper>(
                p_actuator.name, p_actuator.link, p_actuator.length);
            break;
        case ActuatorDesc::Type::Speaker:
            p_robot.addActuator<Speaker>(p_actuator.name);
            break;
        case ActuatorDesc::Type::MobileBase:
            need(p_actuator.wheels.has_value(), "its wheels");
            p_robot.addActuator<MobileBase>(p_actuator.name,
                                            *p_actuator.wheels,
                                            p_actuator.joints,
                                            p_actuator.limits);
            break;
    }
}

// ****************************************************************************
//! What a robot has besides its model.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::RobotSetup setup;
//! setup.home.angles["joint2"] = 0.3_rad;
//! setup.actuators.push_back({ .name = "arm" }); // every joint, one name
//! setup.actuators.push_back({ .name = "gripper",
//!                             .type = robotik::ActuatorDesc::Type::Vacuum,
//!                             .link = "tool_tip" });
//! robotik::RobotRuntime& robot = team.addRobot("arm", "arm.urdf");
//! robotik::configure(robot, setup);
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
};

// ----------------------------------------------------------------------------
//! Gives a robot its posture, the limits of its joints and its actuators.
//! @param p_robot The robot, not active yet.
//! @param p_setup What it has.
//! @throws std::invalid_argument for a joint that the model does not have, a
//!   joint given in the wrong unit, or as @ref addActuator.
// ----------------------------------------------------------------------------
inline void configure(RobotRuntime& p_robot, RobotSetup const& p_setup)
{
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
    for (ActuatorDesc const& actuator : p_setup.actuators)
    {
        addActuator(p_robot, actuator);
    }
}

} // namespace robotik
