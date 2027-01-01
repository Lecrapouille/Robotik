// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A robot carried by another (RoboticCell::mount): its base follows a link of
// its carrier, on hardware as in simulation.

#include "main.hpp"

#include "RobotIK/Robot/RoboticCell.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>

using namespace robotik::literals;

namespace
{
//! A base that turns in place at 1 rad/s, as a driver would measure it.
class TurningBase final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override
    {
        m_time = 0.0;
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds p_dt) noexcept override
    {
        m_time += p_dt.value();
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_robot) noexcept override
    {
        robotik::BaseState base;
        base.pose.position = robotik::Vector3(1.0, 2.0, 0.1);
        base.pose.rotation = robotik::Quaternion::fromAngleAxis(
            robotik::Radians(m_time), { 0.0, 0.0, 1.0 });
        base.twist.angular.z = robotik::AngularVelocity(1.0);
        p_robot.measureBase(base);
        p_robot.followPositionTargets();
    }

private:

    double m_time = 0.0;
};

//! A driver whose joints stay where they are.
class StillJoints final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
    }
};
} // namespace

// -----------------------------------------------------------------------------
//! The carried robot stands on its carrier at each step: pose from the
//! link and the offset, speed of that point of the carrier.
TEST(Mount, TheCarriedBaseFollowsTheLinkOfItsCarrier)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    robotik::RoboticCell team;
    robotik::RobotRuntime& base = team.addRobot("base", urdf);
    robotik::RobotRuntime& arm = team.addRobot("arm", urdf);
    base.connect(std::make_unique<TurningBase>());
    arm.connect(std::make_unique<StillJoints>());
    robotik::Pose const offset{ robotik::Vector3(0.5, 0.0, 0.2),
                                robotik::Quaternion{} };
    team.mount(arm, base, "", offset);
    EXPECT_EQ(team.findCarrier(arm), &base);
    EXPECT_EQ(team.findCarrier(base), nullptr);
    robotik::require(team.activate());

    for (int i = 0; i < 50; ++i)
    {
        ASSERT_EQ(team.step(0.01_s), robotik::RobotRuntime::StepStatus::OK);
    }
    double const yaw = 0.5;
    robotik::BaseState const& carried = arm.trueBase();
    EXPECT_NEAR(carried.pose.position.x, 1.0 + 0.5 * std::cos(yaw), 1e-9);
    EXPECT_NEAR(carried.pose.position.y, 2.0 + 0.5 * std::sin(yaw), 1e-9);
    EXPECT_NEAR(carried.pose.position.z, 0.3, 1e-9);
    // The point 0.5 m from the axis moves at 0.5 m/s, across the arm.
    EXPECT_NEAR(carried.twist.linear.x.value(), -0.5 * std::sin(yaw), 1e-9);
    EXPECT_NEAR(carried.twist.linear.y.value(), 0.5 * std::cos(yaw), 1e-9);
    EXPECT_NEAR(carried.twist.angular.z.value(), 1.0, 1e-9);
    // The skills of the arm see the same base (localization: truth).
    EXPECT_NEAR(
        arm.robot().base().pose.position.x, carried.pose.position.x, 1e-12);
}

// -----------------------------------------------------------------------------
//! One carrier per robot, one level deep, before the team starts.
TEST(Mount, RefusesWhatIsNotOneLevelBeforeTheStart)
{
    std::filesystem::path const urdf =
        repoFile("tests/data/robots/simple_revolute_robot.urdf");
    robotik::RoboticCell team;
    robotik::RobotRuntime& base = team.addRobot("base", urdf);
    robotik::RobotRuntime& arm = team.addRobot("arm", urdf);
    robotik::RobotRuntime& hand = team.addRobot("hand", urdf);
    robotik::Pose const here{ robotik::Vector3::ZERO, robotik::Quaternion{} };
    EXPECT_THROW(team.mount(base, base, "", here), std::invalid_argument);
    EXPECT_THROW(team.mount(arm, base, "no_link", here), std::invalid_argument);
    team.mount(arm, base, "", here);
    EXPECT_THROW(team.mount(arm, hand, "", here), std::invalid_argument);
    EXPECT_THROW(team.mount(hand, arm, "", here), std::invalid_argument);
    EXPECT_THROW(team.mount(base, hand, "", here), std::invalid_argument);
    for (robotik::RobotRuntime* robot : { &base, &arm, &hand })
    {
        robot->connect(std::make_unique<StillJoints>());
    }
    robotik::require(team.activate());
    EXPECT_THROW(team.mount(hand, base, "", here), std::logic_error);
}
