// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Mobility/WheelLayout.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Mobility/MobileManipulator.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <cmath>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The arm with six joints, without physics, at a posture of work.
static robotik::StandaloneRobot workingArm()
{
    robotik::StandaloneRobot::Setup setup;
    setup.physics = std::nullopt;
    setup.home.angles = { { "joint1", 0.0_rad }, { "joint2", 0.3_rad },
                          { "joint3", 1.3_rad }, { "joint4", 0.0_rad },
                          { "joint5", 0.5_rad }, { "joint6", 0.0_rad } };
    return robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis", setup));
}

// -----------------------------------------------------------------------------
//! Where the tool ends after @p p_seconds of whole-body control, with ideal
//! base and joints (the speeds are integrated as they are commanded).
struct WholeBodyRun
{
    robotik::Pose base;
    std::vector<double> q;
    robotik::MobileManipulator::Command last;
};

// -----------------------------------------------------------------------------
static WholeBodyRun drive(robotik::MobileManipulator& p_body,
                          robotik::Pose const& p_target,
                          std::vector<double> p_q,
                          double p_seconds)
{
    WholeBodyRun run{ .base = robotik::Pose{},
                      .q = std::move(p_q),
                      .last = {} };
    robotik::Seconds const dt = 0.01_s;
    for (int step = 0; step < static_cast<int>(p_seconds / dt.value()); ++step)
    {
        run.last = p_body.track(p_target, run.base, run.q);
        run.base = robotik::integrate(run.base, run.last.base, dt);
        for (std::size_t j = 0; j < run.q.size(); ++j)
        {
            run.q[j] += run.last.joints[j] * dt.value();
        }
    }
    run.last = p_body.track(p_target, run.base, run.q);
    return run;
}

// -----------------------------------------------------------------------------
TEST(MobileManipulator, JacobianMatchesFiniteDifferences)
{
    robotik::StandaloneRobot arm = workingArm();
    robotik::Kinematics const& model = arm.robot().getKinematics();
    std::size_t const tool = model.getFrameId(arm.robot().getTool());
    std::span<double const> const now = model.getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    std::vector<double> jacobian(6 * model.countV());
    robotik::Pose const pose = model.getFrameJacobian(tool, q, jacobian);
    EXPECT_LT(robotik::distance(pose, model.getFramePose(tool, q)).value(),
              1e-12);

    double const step = 1e-6;
    for (std::size_t j = 0; j < model.countV(); ++j)
    {
        std::vector<double> moved = q;
        moved[j] += step;
        robotik::Vector3 const speed =
            (model.getFramePose(tool, moved).position - pose.position) / step;
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            EXPECT_NEAR(jacobian[axis * model.countV() + j], speed[axis], 1e-4)
                << "joint " << j << " axis " << axis;
        }
    }
}

// -----------------------------------------------------------------------------
TEST(MobileManipulator, HolonomicBaseBringsTheToolOutOfReach)
{
    robotik::StandaloneRobot arm = workingArm();
    robotik::Kinematics const& model = arm.robot().getKinematics();
    std::size_t const tool = model.getFrameId(arm.robot().getTool());
    robotik::Pose const mount{ { 0.0, 0.0, 0.12 }, {} };
    robotik::MobileManipulator body(model, tool, mount, true);
    ASSERT_EQ(body.countUnknowns(), 3U + model.countV());

    // 1.5 m ahead and 0.5 m aside, turned by 0.5 rad: the arm alone is
    // under 1 m long.
    std::span<double const> const now = model.getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    robotik::Pose const start = mount * model.getFramePose(tool, q);
    robotik::Pose const target{
        start.position + robotik::Vector3(1.5, 0.5, 0.0),
        robotik::Quaternion::rotation(0.5_rad, 0.0, 0.0, 1.0) * start.rotation
    };
    WholeBodyRun const run = drive(body, target, q, 10.0);
    EXPECT_LT(run.last.distance.value(), 1e-3);
    EXPECT_LT(run.last.angle.value(), 1e-3);
    EXPECT_GT(run.base.position[0], 1.0) << "the base did not carry the arm";

    // The tool stays still once there: the command is near zero.
    EXPECT_LT(std::abs(run.last.base.forward.value()), 1e-3);
    EXPECT_LT(std::abs(run.last.base.lateral.value()), 1e-3);
}

// -----------------------------------------------------------------------------
TEST(MobileManipulator, DifferentialBaseNeverSlidesSideways)
{
    robotik::StandaloneRobot arm = workingArm();
    robotik::Kinematics const& model = arm.robot().getKinematics();
    std::size_t const tool = model.getFrameId(arm.robot().getTool());
    robotik::Pose const mount{ { 0.0, 0.0, 0.12 }, {} };
    robotik::MobileManipulator body(model, tool, mount, false);
    ASSERT_EQ(body.countUnknowns(), 2U + model.countV());

    std::span<double const> const now = model.getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    robotik::Pose const start = mount * model.getFramePose(tool, q);
    robotik::Pose const target{
        start.position + robotik::Vector3(1.2, 0.3, 0.0), start.rotation
    };
    WholeBodyRun const run = drive(body, target, q, 15.0);
    EXPECT_LT(run.last.distance.value(), 1e-3);
    EXPECT_LT(run.last.angle.value(), 1e-3);
    EXPECT_EQ(run.last.base.lateral.value(), 0.0);
}

// -----------------------------------------------------------------------------
TEST(MobileManipulator, KeepsTheSpeedLimits)
{
    robotik::StandaloneRobot arm = workingArm();
    robotik::Kinematics const& model = arm.robot().getKinematics();
    std::size_t const tool = model.getFrameId(arm.robot().getTool());
    robotik::MobileManipulator body(model, tool, robotik::Pose{}, true);
    body.setLimits({ .linear = robotik::LinearVelocity(0.2),
                     .turn = robotik::AngularVelocity(0.3),
                     .joint = robotik::AngularVelocity(0.4) });

    std::span<double const> const now = model.getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    robotik::Pose const far{ { 10.0, -5.0, 0.5 }, {} };
    robotik::MobileManipulator::Command const command =
        body.track(far, robotik::Pose{}, q);
    EXPECT_LE(
        std::hypot(command.base.forward.value(), command.base.lateral.value()),
        0.2 + 1e-9);
    EXPECT_LE(std::abs(command.base.yaw.value()), 0.3 + 1e-9);
    for (double const speed : command.joints)
    {
        EXPECT_LE(std::abs(speed), 0.4 + 1e-9);
    }
    EXPECT_GT(command.distance.value(), 10.0);

    // A wrong count of joints gives no motion.
    std::vector<double> const short_q(2, 0.0);
    robotik::MobileManipulator::Command const none =
        body.track(far, robotik::Pose{}, short_q);
    EXPECT_EQ(none.base.forward.value(), 0.0);
}
