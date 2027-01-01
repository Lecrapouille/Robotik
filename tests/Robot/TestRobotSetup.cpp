// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What a robot has besides its model, given as data.

#include "main.hpp"

#include "RobotIK/Robot/RobotSetup.hpp"

#include <array>
#include <limits>
#include <memory>

using namespace robotik::literals;
using robotik::ActuatorDesc;

// ****************************************************************************
//! A robot with a backend that counts its resets.
// ****************************************************************************
class RobotSetup: public ::testing::Test
{
protected:

    struct Motors final: public robotik::RobotBackend
    {
        // ---------------------------------------------------------------------
        explicit Motors(int& p_resets) : resets(p_resets) {}

        // ---------------------------------------------------------------------
        void attach(robotik::RobotIo& /*p_io*/) override {}
        // -----------------------------------------------------------------------------
        void write(robotik::RobotIo& /*p_io*/,
                   robotik::Seconds /*p_dt*/) noexcept override
        {
        }
        // -----------------------------------------------------------------------------
        void read(robotik::RobotIo& p_io) noexcept override
        {
            p_io.followPositionTargets();
        }
        // -----------------------------------------------------------------------------
        void reset(robotik::RobotIo& /*p_io*/) override
        {
            ++resets;
        }

        int& resets;
    };

    // -------------------------------------------------------------------------
    //! The setup is refused for this reason, and it changes nothing.
    void expectRefused(robotik::RobotSetup p_setup, std::string const& p_why)
    {
        // Correct, and first: it must not be there after the refusal.
        p_setup.home.angles[turning] = 0.7_rad;
        p_setup.joint_rates.angles[turning] = {
            robotik::AngularAcceleration(3.0), robotik::AngularJerk(30.0)
        };
        p_setup.actuators.insert(p_setup.actuators.begin(),
                                 { "voice", ActuatorDesc::Speaker{} });
        int const resets_before = resets;
        auto const joint = joints.requireRevolute(turning);
        double const position = joints.target(joint.id());
        double const acceleration =
            joints.limits(joint).acceleration.value();
        std::size_t const devices = robot.robot().actuators().countDevices();

        auto const done = robotik::configure(robot, p_setup);
        ASSERT_FALSE(done);
        EXPECT_THAT(done.error(), HasSubstr(p_why));
        EXPECT_EQ(resets, resets_before);
        EXPECT_EQ(joints.target(joint.id()), position);
        EXPECT_EQ(joints.home(joint).value(), 0.0);
        EXPECT_EQ(joints.limits(joint).acceleration.value(), acceleration);
        EXPECT_EQ(robot.robot().actuators().countDevices(), devices);
    }

    // -------------------------------------------------------------------------
    void expectRefused(ActuatorDesc const& p_actuator, std::string const& p_why)
    {
        robotik::RobotSetup setup;
        setup.actuators.push_back(p_actuator);
        expectRefused(setup, p_why);
    }

    robotik::RobotRuntime robot{ repoFile(
        "tests/data/robots/simple_diff_drive_robot.urdf") };
    robotik::JointSet& joints = robot.robot().joints();
    std::string const turning = "left_wheel_joint";
    std::vector<std::string> const wheels{ "left_wheel_joint",
                                           "right_wheel_joint" };
    int resets = 0;
};

// -----------------------------------------------------------------------------
TEST_F(RobotSetup, GivesThePostureTheLimitsAndEachKindOfActuator)
{
    robotik::RobotSetup setup;
    setup.home.angles[turning] = 0.3_rad;
    setup.joint_rates.angles[turning] = { robotik::AngularAcceleration(5.0),
                                          robotik::AngularJerk(50.0) };
    auto const layout =
        robotik::require(robotik::WheelLayout::differential(0.1_m, 0.4_m));
    setup.actuators = {
        { "drive", ActuatorDesc::MobileBase{ layout, wheels } },
        { "voice", ActuatorDesc::Speaker{} },
        { "cup", ActuatorDesc::Vacuum{ .length = 0.05_m } },
    };
    robotik::require(robotik::configure(robot, setup));
    // A second call adds devices and keeps the posture.
    robotik::require(robotik::configure(
        robot,
        { .actuators = { { .name = "arm" },
                         { "motor", ActuatorDesc::Motor{ turning } } } }));

    robotik::Revolute const first = joints.requireRevolute(turning);
    EXPECT_EQ(joints.home(first).value(), 0.3);
    EXPECT_EQ(joints.limits(first).jerk.value(), 50.0);
    robotik::Robot const& skills = robot.robot();
    // No joint named: the group takes them all.
    EXPECT_EQ(
        skills.requireActuator<robotik::JointGroup>("arm").joints().size(),
        joints.countJoints());
    EXPECT_NO_THROW((void)skills.requireActuator<robotik::Motor>("motor"));
    EXPECT_NO_THROW((void)skills.requireActuator<robotik::Speaker>("voice"));
    EXPECT_NO_THROW(
        (void)skills.requireActuator<robotik::VacuumGripper>("cup"));
    EXPECT_NO_THROW((void)skills.requireActuator<robotik::MobileBase>("drive"));
    // The word of the world file.
    EXPECT_STREQ(typeOf(setup.actuators[0]), "mobile_base");
}

// -----------------------------------------------------------------------------
TEST_F(RobotSetup, ARefusedSetupChangesNothing)
{
    robot.connect(std::make_unique<Motors>(resets));
    robotik::RobotSetup setup;
    setup.home.angles["wrist"] = 0.1_rad;
    expectRefused(setup, "unknown joint 'wrist'");
    setup = {};
    setup.home.lengths["right_wheel_joint"] = 0.1_m;
    expectRefused(setup, "joint 'right_wheel_joint' turns: it needs an angle");
    setup = {};
    setup.home.angles["right_wheel_joint"] =
        robotik::Radians(std::numeric_limits<double>::quiet_NaN());
    expectRefused(setup, "not a number");
    setup = {};
    setup.joint_rates.angles["right_wheel_joint"] = {
        robotik::AngularAcceleration(0.0), robotik::AngularJerk(1.0)
    };
    expectRefused(setup, "must be positive");
}

// -----------------------------------------------------------------------------
TEST_F(RobotSetup, ARefusedActuatorSaysWhy)
{
    robot.connect(std::make_unique<Motors>(resets));
    auto const layout =
        robotik::require(robotik::WheelLayout::differential(0.1_m, 0.4_m));
    expectRefused(ActuatorDesc{}, "no name");
    expectRefused({ "voice", ActuatorDesc::JointGroup{} },
                  "duplicated device 'voice'");
    expectRefused({ "arm", ActuatorDesc::JointGroup{ { "elbow" } } },
                  "actuator 'arm': unknown joint 'elbow'");
    expectRefused({ "motor", ActuatorDesc::Motor{} }, "unknown joint ''");
    expectRefused({ "cup", ActuatorDesc::Vacuum{ .link = "hand" } },
                  "actuator 'cup': unknown link 'hand'");
    expectRefused({ "drive", ActuatorDesc::MobileBase{ layout, { turning } } },
                  "2 wheels need as many joints, not 1");
    // Also against what the robot has already.
    robotik::require(robotik::configure(
        robot,
        { .actuators = { { "motor", ActuatorDesc::Motor{ turning } } } }));
    expectRefused({ "motor", ActuatorDesc::Speaker{} }, "duplicated device");
}

// -----------------------------------------------------------------------------
//! A robot in service must not jump because a program describes it again.
TEST_F(RobotSetup, APreparedOrActiveRobotRefusesAnySetup)
{
    robot.connect(std::make_unique<Motors>(resets));
    robotik::require(robot.prepare());
    expectRefused(robotik::RobotSetup{}, "already prepared or active");
    robotik::require(robot.activate());
    expectRefused(robotik::RobotSetup{}, "already prepared or active");
}

// -----------------------------------------------------------------------------
TEST_F(RobotSetup, AGroupNamesActuatorsOfTheRobot)
{
    robotik::RobotSetup setup;
    setup.actuators = { { "left", ActuatorDesc::Motor{ wheels[0] } },
                        { "right", ActuatorDesc::Motor{ wheels[1] } } };
    robotik::RobotSetup wrong = setup;
    wrong.groups = { { "both", { "left", "middle" } } };
    expectRefused(wrong, "group 'both': no actuator nor earlier group");
    wrong.groups = { { "left", { "right" } } };
    expectRefused(wrong, "a name that no device nor group has");

    setup.groups = { { "both", { "left", "right" } } };
    robotik::require(robotik::configure(robot, setup));
    EXPECT_EQ(robot.robot().resources().findAll("both").size(), 2U);
}
