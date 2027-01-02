// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotSetup.hpp"

#include <cmath>
#include <set>

namespace robotik
{

// -----------------------------------------------------------------------------
//! A joint of the model, of the kind that the unit of its value asks for.
static Result<JointId>
findJoint(JointSet const& p_joints, std::string const& p_name, bool p_slides)
{
    JointId const id = p_joints.find(p_name);
    if (id == NO_JOINT)
    {
        return failure("unknown joint '" + p_name + "'");
    }
    if (p_joints.isPrismatic(id) != p_slides)
    {
        return failure("joint '" + p_name + "' " +
                       (p_slides ? "turns: it needs an angle"
                                 : "slides: it needs a length"));
    }
    return id;
}

// -----------------------------------------------------------------------------
//! The posture at the start and the limits, for the joints of one kind.
template <class Home, class Rates>
static Result<void> checkJoints(JointSet const& p_joints,
                                Home const& p_home,
                                Rates const& p_rates,
                                bool p_slides)
{
    for (auto const& [name, position] : p_home)
    {
        ROBOTIK_TRY_LET(id, findJoint(p_joints, name, p_slides));
        (void)id;
        if (!std::isfinite(position.value()))
        {
            return failure("home of joint '" + name + "': not a number");
        }
    }
    for (auto const& [name, rates] : p_rates)
    {
        ROBOTIK_TRY_LET(id, findJoint(p_joints, name, p_slides));
        (void)id;
        if (!(rates.acceleration.value() > 0.0) || !(rates.jerk.value() > 0.0))
        {
            return failure("joint '" + name +
                           "': its acceleration and its jerk must be positive");
        }
    }
    return success();
}

// ****************************************************************************
//! Checks one actuator, one function per kind.
// ****************************************************************************
struct Check
{
    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::JointGroup const& p_group) const
    {
        for (std::string const& joint : p_group.joints)
        {
            if (joints.find(joint) == NO_JOINT)
            {
                return failure("unknown joint '" + joint + "'");
            }
        }
        return success();
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::Motor const& p_motor) const
    {
        ROBOTIK_TRY_LET(id, findJoint(joints, p_motor.joint, false));
        (void)id;
        return success();
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::Vacuum const& p_cup) const
    {
        std::string const& link =
            p_cup.link.empty() ? robot.tool() : p_cup.link;
        return robot.kinematics().hasFrame(link)
                   ? success()
                   : failure("unknown link '" + link + "'");
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::Speaker const& /*p_speaker*/) const
    {
        return success();
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::MobileBase const& p_base) const
    {
        if (p_base.joints.size() != p_base.wheels.countWheels())
        {
            return failure(std::to_string(p_base.wheels.countWheels()) +
                           " wheels need as many joints, not " +
                           std::to_string(p_base.joints.size()));
        }
        for (std::string const& joint : p_base.joints)
        {
            ROBOTIK_TRY_LET(id, findJoint(joints, joint, false));
            (void)id;
        }
        return success();
    }

    Robot const& robot;
    JointSet const& joints;
};

// -----------------------------------------------------------------------------
//! One motor for a joint, and one number for a motor.
static Result<void> checkHardware(JointSet const& p_joints,
                                  HardwareProfile const& p_profile)
{
    std::set<std::string_view> moved;
    std::set<int> ids;
    for (HardwareProfile::Motor const& motor : p_profile.motors)
    {
        std::string const where = "hardware, motor of '" + motor.joint + "': ";
        if (p_joints.find(motor.joint) == NO_JOINT)
        {
            return failure(where + "unknown joint");
        }
        if (!moved.insert(motor.joint).second)
        {
            return failure(where + "this joint has a motor already");
        }
        if (!ids.insert(motor.id).second)
        {
            return failure(where + "the id " + std::to_string(motor.id) +
                           " is the one of another motor");
        }
        if (!(motor.ratio > 0.0) || !std::isfinite(motor.ratio))
        {
            return failure(where + "the ratio must be positive");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> checkSetup(RobotRuntime const& p_robot, RobotSetup const& p_setup)
{
    if (p_robot.stage() != RobotRuntime::Stage::CONFIGURED)
    {
        return failure("configure: the robot is already prepared or active");
    }
    Robot const& robot = p_robot.robot();
    JointSet const& joints = robot.joints();
    JointPosture const& home = p_setup.home;
    JointRateLimits const& rates = p_setup.joint_rates;
    ROBOTIK_TRY(checkJoints(joints, home.angles, rates.angles, false));
    ROBOTIK_TRY(checkJoints(joints, home.lengths, rates.lengths, true));

    std::set<std::string_view> names;
    auto const isTaken = [&](std::string const& p_name)
    {
        return p_name.empty() || names.contains(p_name) ||
               robot.actuators().find(p_name) != nullptr ||
               robot.sensors().find(p_name) != nullptr ||
               !robot.resources()
                    .findAll(resourceName(robot.id(), p_name))
                    .empty();
    };
    for (ActuatorDesc const& actuator : p_setup.actuators)
    {
        if (actuator.name.empty())
        {
            return failure("an actuator has no name");
        }
        // Two devices with one name would share one resource.
        if (isTaken(actuator.name))
        {
            return failure("duplicated device '" + actuator.name + "'");
        }
        names.insert(actuator.name);
        ROBOTIK_TRY(within("actuator '" + actuator.name + "'",
                           std::visit(Check{ robot, joints }, actuator.kind)));
    }
    for (ResourceGroup const& group : p_setup.groups)
    {
        std::string const where = "group '" + group.name + "'";
        if (group.members.empty() || isTaken(group.name))
        {
            return failure(where + ": it needs members, and a name that no "
                                   "device nor group has");
        }
        for (std::string const& member : group.members)
        {
            if (!names.contains(member) &&
                robot.actuators().find(member) == nullptr)
            {
                return failure(where + ": no actuator nor earlier group '" +
                               member + "'");
            }
        }
        names.insert(group.name);
    }
    for (SensorDesc const& sensor : p_setup.sensors)
    {
        std::string const link = linkOf(sensor);
        if (sensor.name.empty() || isTaken(sensor.name))
        {
            return failure("sensor '" + sensor.name +
                           "': it needs a name that no device has");
        }
        if (!link.empty() && !robot.kinematics().hasFrame(link))
        {
            return failure("sensor '" + sensor.name + "': unknown link '" +
                           link + "'");
        }
        names.insert(sensor.name);
    }
    return checkHardware(joints, p_setup.hardware);
}

} // namespace robotik
