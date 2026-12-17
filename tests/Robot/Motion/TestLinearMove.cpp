// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"

#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The arm with six joints, without physics, at a posture of work; @p_wrist
//! is the angle of joint 5 (0: the wrist is aligned, a singular posture).
static robotik::StandaloneRobot armAt(robotik::Radians p_wrist,
                                      bool p_physics = false)
{
    robotik::StandaloneRobot::Setup setup;
    if (!p_physics)
    {
        setup.physics = std::nullopt;
    }
    setup.home.angles = { { "joint1", 0.0_rad }, { "joint2", 0.3_rad },
                          { "joint3", 1.3_rad }, { "joint4", 0.0_rad },
                          { "joint5", p_wrist }, { "joint6", 0.0_rad } };
    return robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis", setup));
}

// -----------------------------------------------------------------------------
//! The joint values of @p_robot as a configuration of its model.
static std::vector<double> modelQ(robotik::Robot const& p_robot,
                                  std::span<double const> p_joints)
{
    std::span<double const> const now =
        p_robot.getKinematics().getConfiguration();
    std::vector<double> q(now.begin(), now.end());
    std::vector<int> const& indices = p_robot.getModel().q_indices;
    for (std::size_t id = 0; id < p_joints.size(); ++id)
    {
        if (indices[id] >= 0)
        {
            q[static_cast<std::size_t>(indices[id])] = p_joints[id];
        }
    }
    return q;
}

// -----------------------------------------------------------------------------
//! Distance from @p_point to the segment [@p_a, @p_b].
static double toSegment(robotik::Vector3 const& p_point,
                        robotik::Vector3 const& p_a,
                        robotik::Vector3 const& p_b)
{
    robotik::Vector3 const ab = p_b - p_a;
    double const length2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
    robotik::Vector3 const ap = p_point - p_a;
    double t = (ap.x * ab.x + ap.y * ab.y + ap.z * ab.z) / length2;
    t = std::clamp(t, 0.0, 1.0);
    return robotik::distance(p_point, p_a + ab * t).value();
}

// -----------------------------------------------------------------------------
//! The pose of the tool for the joints of a row of the move.
static robotik::Pose toolAt(robotik::Robot const& p_robot,
                            robotik::Motion const& p_motion,
                            robotik::MotionState const& p_state)
{
    std::vector<double> joints(p_robot.getJoints().getPositions().begin(),
                               p_robot.getJoints().getPositions().end());
    for (std::size_t i = 0; i < p_motion.ids.size(); ++i)
    {
        joints[p_motion.ids[i]] = p_state.position[i];
    }
    return p_robot.getKinematics().requireFramePose(p_robot.getTool(),
                                                    modelQ(p_robot, joints));
}

// -----------------------------------------------------------------------------
TEST(LinearMove, TheToolStaysOnTheLine)
{
    robotik::StandaloneRobot arm = armAt(1.54_rad);
    robotik::Robot& robot = arm.robot();
    robotik::JointSet const& joints = robot.getJoints();
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    robotik::Pose goal = start;
    goal.position = goal.position + robotik::Vector3(0.05, 0.08, -0.1);

    auto const motion = robotik::planLinearMove(robot,
                                                robotik::restingState(joints),
                                                robot.getTool(),
                                                goal,
                                                robotik::limitsOf(joints));
    ASSERT_TRUE(motion) << motion.error();
    EXPECT_EQ(motion.value().kind, robotik::Motion::Kind::Linear);
    robotik::MotionState state;
    double worst = 0.0;
    for (double t = 0.0; t <= motion.value().duration.value(); t += 0.001)
    {
        robotik::sample(motion.value(), robotik::Seconds(t), state);
        worst =
            std::max(worst,
                     toSegment(toolAt(robot, motion.value(), state).position,
                               start.position,
                               goal.position));
    }
    EXPECT_LT(worst, 1e-4) << "the tool leaves the line by " << worst << " m";
    robotik::sample(motion.value(), motion.value().duration, state);
    EXPECT_LT(robotik::distance(toolAt(robot, motion.value(), state).position,
                                goal.position)
                  .value(),
              1e-4);
}

// -----------------------------------------------------------------------------
TEST(LinearMove, ALineAcrossTheAlignedWristIsRefused)
{
    // The two ends: the wrist bent one way, then the other way.
    robotik::StandaloneRobot arm = armAt(0.3_rad);
    robotik::Robot& robot = arm.robot();
    robotik::JointSet const& joints = robot.getJoints();
    std::vector<double> other(joints.getPositions().begin(),
                              joints.getPositions().end());
    other[joints.require("joint5")] = -0.3;
    robotik::Pose const goal = robot.getKinematics().requireFramePose(
        robot.getTool(), modelQ(robot, other));

    auto const motion = robotik::planLinearMove(robot,
                                                robotik::restingState(joints),
                                                robot.getTool(),
                                                goal,
                                                robotik::limitsOf(joints));
    ASSERT_FALSE(motion);
    EXPECT_EQ(motion.error().rfind("singular", 0), 0U) << motion.error();
}

// -----------------------------------------------------------------------------
TEST(LinearMove, ALineTooFastForAJointIsSlowedDown)
{
    robotik::StandaloneRobot arm = armAt(1.54_rad);
    robotik::Robot& robot = arm.robot();
    robotik::JointSet const& joints = robot.getJoints();
    robotik::Pose goal = robot.requireFramePose(robot.getTool());
    goal.position.z -= 0.1;

    robotik::MotionLimits limits = robotik::limitsOf(joints);
    limits.tool_speed = robotik::LinearVelocity(10.0);
    limits.tool_acceleration = robotik::LinearAcceleration(100.0);
    for (double& v : limits.velocity)
    {
        v = 0.2;
    }
    auto const motion = robotik::planLinearMove(
        robot, robotik::restingState(joints), robot.getTool(), goal, limits);
    ASSERT_TRUE(motion) << motion.error();
    robotik::Motion const& m = motion.value();
    for (std::size_t k = 0; k < m.velocities.size(); ++k)
    {
        ASSERT_LE(std::abs(m.velocities[k]), 0.2 * 1.001);
    }
    EXPECT_GT(m.duration.value(), 0.1 / 10.0 * 5.0);
}

// -----------------------------------------------------------------------------
TEST(LinearMove, AGoalOutOfReachIsRefused)
{
    robotik::StandaloneRobot arm = armAt(1.54_rad);
    robotik::Robot& robot = arm.robot();
    robotik::Pose goal = robot.requireFramePose(robot.getTool());
    goal.position.x += 3.0;
    auto const motion =
        robotik::planLinearMove(robot,
                                robotik::restingState(robot.getJoints()),
                                robot.getTool(),
                                goal,
                                robotik::limitsOf(robot.getJoints()));
    ASSERT_FALSE(motion);
    EXPECT_EQ(motion.error().rfind("no_ik_solution", 0), 0U) << motion.error();
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, FailsWithTheCodeOfTheReasonBeforeMoving)
{
    robotik::StandaloneRobot arm = armAt(1.54_rad);
    robotik::Robot& robot = arm.robot();
    robotik::Pose goal = robot.requireFramePose(robot.getTool());
    goal.position.x += 3.0;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill skill("", goal);
    std::vector<double> const before(robot.getJoints().getPositions().begin(),
                                     robot.getJoints().getPositions().end());
    EXPECT_EQ(skill.tick(context, 0.01_s), robotik::Status::FAILURE);
    EXPECT_EQ(skill.failure().code, "no_ik_solution");
    for (robotik::JointId id = 0; id < before.size(); ++id)
    {
        EXPECT_DOUBLE_EQ(robot.getJoints().getTarget(id), before[id]);
    }
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, TheArmGoesDownStraightWithPhysics)
{
    robotik::StandaloneRobot arm = armAt(1.54_rad, true);
    robotik::Robot& robot = arm.robot();
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    robotik::Pose goal = start;
    goal.position.z -= 0.08;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill skill("", goal);
    robotik::Status status = robotik::Status::RUNNING;
    double worst = 0.0;
    for (int i = 0; i < 1000 && status == robotik::Status::RUNNING; ++i)
    {
        status = skill.tick(context, 0.01_s);
        arm.step(0.01_s);
        worst = std::max(
            worst,
            toSegment(robot.requireFramePose(robot.getTool()).position,
                      start.position,
                      goal.position));
    }
    ASSERT_EQ(status, robotik::Status::SUCCESS) << skill.failure().why;
    EXPECT_LT(robotik::distance(robot.requireFramePose(robot.getTool()).position,
                                goal.position)
                  .value(),
              0.005);
    // The real arm lags behind its reference: a few millimetres at most.
    EXPECT_LT(worst, 0.005) << "the tool leaves the line by " << worst << " m";
}
