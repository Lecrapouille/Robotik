// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What a robot has besides its model, given as data.

#include "main.hpp"

#include "RobotIK/Robot/RobotSetup.hpp"

using namespace robotik::literals;
using robotik::ActuatorDesc;

// -----------------------------------------------------------------------------
TEST(RobotSetup, GivesThePostureTheLimitsAndTheActuators)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::JointSet& joints = robot.robot().getJoints();
    std::string const joint = joints.getName(0);

    robotik::RobotSetup setup;
    setup.home.angles[joint] = 0.3_rad;
    setup.joint_rates.angles[joint] = { robotik::AngularAcceleration(5.0),
                                        robotik::AngularJerk(50.0) };
    setup.actuators.push_back({ .name = "arm" });
    setup.actuators.push_back({ .name = "motor",
                                .type = ActuatorDesc::Type::Motor,
                                .joints = { joint } });
    setup.actuators.push_back(
        { .name = "voice", .type = ActuatorDesc::Type::Speaker });
    robotik::configure(robot, setup);

    robotik::Revolute const first = joints.requireRevolute(joint);
    EXPECT_EQ(joints.getHome(first).value(), 0.3);
    EXPECT_EQ(joints.getLimits(first).jerk.value(), 50.0);
    robotik::Robot const& skills = robot.robot();
    // No joint named: the group takes them all.
    EXPECT_EQ(
        skills.requireActuator<robotik::JointGroup>("arm").getJoints().size(),
        joints.countJoints());
    EXPECT_NO_THROW((void)skills.requireActuator<robotik::Motor>("motor"));
    EXPECT_NO_THROW((void)skills.requireActuator<robotik::Speaker>("voice"));
}

// -----------------------------------------------------------------------------
TEST(RobotSetup, AMissingFieldIsAMistakeInTheProgram)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto const add = [&robot](ActuatorDesc::Type p_type)
    { robotik::addActuator(robot, { .name = "one", .type = p_type }); };
    EXPECT_THROW(add(ActuatorDesc::Type::Motor), std::invalid_argument);
    EXPECT_THROW(add(ActuatorDesc::Type::MobileBase), std::invalid_argument);
    EXPECT_EQ(robot.robot().getActuators().countDevices(), 0U);
    // The word of the world file.
    EXPECT_STREQ(toString(ActuatorDesc::Type::MobileBase), "mobile_base");
}
