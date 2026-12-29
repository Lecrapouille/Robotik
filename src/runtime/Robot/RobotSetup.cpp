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
        // A group without name takes them all.
        for (JointId id = 0; id < joints.countJoints(); ++id)
        {
            if (p_group.joints.empty())
            {
                driven.insert(id);
            }
        }
        for (std::string const& joint : p_group.joints)
        {
            driven.insert(joints.find(joint));
        }
        return success();
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::Motor const& p_motor) const
    {
        ROBOTIK_TRY_LET(id, findJoint(joints, p_motor.joint, false));
        driven.insert(id);
        return success();
    }

    // -------------------------------------------------------------------------
    Result<void> operator()(ActuatorDesc::Vacuum const& p_cup) const
    {
        std::string const& link =
            p_cup.link.empty() ? robot.getTool() : p_cup.link;
        return robot.getKinematics().hasFrame(link)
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
            // Two skills would drive the same wheel.
            if (joints.getGuard(id) != NO_RESOURCE || !driven.insert(id).second)
            {
                return failure("joint '" + joint +
                               "' is already driven by another actuator");
            }
        }
        return success();
    }

    Robot const& robot;
    JointSet const& joints;
    //! Joints that the actuators before this one drive.
    std::set<JointId>& driven;
};

// -----------------------------------------------------------------------------
Result<void> checkSetup(RobotRuntime const& p_robot, RobotSetup const& p_setup)
{
    if (p_robot.getStage() != RobotRuntime::Stage::CONFIGURED)
    {
        return failure("configure: the robot is already prepared or active");
    }
    Robot const& robot = p_robot.robot();
    JointSet const& joints = robot.getJoints();
    JointPosture const& home = p_setup.home;
    JointRateLimits const& rates = p_setup.joint_rates;
    ROBOTIK_TRY(checkJoints(joints, home.angles, rates.angles, false));
    ROBOTIK_TRY(checkJoints(joints, home.lengths, rates.lengths, true));

    std::set<std::string_view> names;
    std::set<JointId> driven;
    for (ActuatorDesc const& actuator : p_setup.actuators)
    {
        if (actuator.name.empty())
        {
            return failure("an actuator has no name");
        }
        // Two devices with one name would share one resource.
        if (!names.insert(actuator.name).second ||
            robot.getActuators().find(actuator.name) != nullptr ||
            robot.getSensors().find(actuator.name) != nullptr)
        {
            return failure("duplicated device '" + actuator.name + "'");
        }
        ROBOTIK_TRY(
            within("actuator '" + actuator.name + "'",
                   std::visit(Check{ robot, joints, driven }, actuator.kind)));
    }
    return success();
}

} // namespace robotik
