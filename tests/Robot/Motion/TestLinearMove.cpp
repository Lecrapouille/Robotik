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
#include "RobotIK/Robot/Motion/LinePlanner.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The arm with six joints, without physics, at a posture of work; @p_wrist
//! is the angle of joint 5 (0: the wrist is aligned, a singular posture).
static std::unique_ptr<robotik::RobotScene> armAt(robotik::Radians p_wrist,
                                                  bool p_physics = false)
{
    robotik::RobotScene::Setup setup;
    if (!p_physics)
    {
        setup.physics = std::nullopt;
    }
    setup.home.angles = { { "joint1", 0.0_rad }, { "joint2", 0.3_rad },
                          { "joint3", 1.3_rad }, { "joint4", 0.0_rad },
                          { "joint5", p_wrist }, { "joint6", 0.0_rad } };
    return robotik::require(robotik::RobotScene::open(
        "robotik.robots.generic.arm6.robot_6axis", setup));
}

// -----------------------------------------------------------------------------
//! The joint values of @p_robot as a configuration of its model.
static std::vector<double> modelQ(robotik::Robot const& p_robot,
                                  std::span<double const> p_joints)
{
    std::span<double const> const now = p_robot.kinematics().configuration();
    std::vector<double> q(now.begin(), now.end());
    std::vector<int> const& indices = p_robot.model().q_indices;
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
    std::vector<double> joints(p_robot.joints().positions().begin(),
                               p_robot.joints().positions().end());
    for (std::size_t i = 0; i < p_motion.ids.size(); ++i)
    {
        joints[p_motion.ids[i]] = p_state.position[i];
    }
    return p_robot.kinematics().requireFramePose(p_robot.tool(),
                                                 modelQ(p_robot, joints));
}

// -----------------------------------------------------------------------------
TEST(LinearMove, TheToolStaysOnTheLine)
{
    auto arm = armAt(1.54_rad);
    robotik::Robot& robot = arm->robot();
    robotik::JointSet const& joints = robot.joints();
    robotik::Pose const start = robot.requireFramePose(robot.tool());
    robotik::Pose goal = start;
    goal.position = goal.position + robotik::Vector3(0.05, 0.08, -0.1);

    auto const motion = robotik::planLinearMove(robot,
                                                robotik::restingState(joints),
                                                robot.tool(),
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
    auto arm = armAt(0.3_rad);
    robotik::Robot& robot = arm->robot();
    robotik::JointSet const& joints = robot.joints();
    std::vector<double> other(joints.positions().begin(),
                              joints.positions().end());
    other[joints.require("joint5")] = -0.3;
    robotik::Pose const goal =
        robot.kinematics().requireFramePose(robot.tool(), modelQ(robot, other));

    auto const motion = robotik::planLinearMove(robot,
                                                robotik::restingState(joints),
                                                robot.tool(),
                                                goal,
                                                robotik::limitsOf(joints));
    ASSERT_FALSE(motion);
    EXPECT_EQ(motion.error().rfind("singular", 0), 0U) << motion.error();
}

// -----------------------------------------------------------------------------
TEST(LinearMove, ALineTooFastForAJointIsSlowedDown)
{
    auto arm = armAt(1.54_rad);
    robotik::Robot& robot = arm->robot();
    robotik::JointSet const& joints = robot.joints();
    robotik::Pose goal = robot.requireFramePose(robot.tool());
    goal.position.z -= 0.1;

    robotik::MotionLimits limits = robotik::limitsOf(joints);
    limits.tool_speed = robotik::LinearVelocity(10.0);
    limits.tool_acceleration = robotik::LinearAcceleration(100.0);
    for (double& v : limits.velocity)
    {
        v = 0.2;
    }
    auto const motion = robotik::planLinearMove(
        robot, robotik::restingState(joints), robot.tool(), goal, limits);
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
    auto arm = armAt(1.54_rad);
    robotik::Robot& robot = arm->robot();
    robotik::Pose goal = robot.requireFramePose(robot.tool());
    goal.position.x += 3.0;
    auto const motion =
        robotik::planLinearMove(robot,
                                robotik::restingState(robot.joints()),
                                robot.tool(),
                                goal,
                                robotik::limitsOf(robot.joints()));
    ASSERT_FALSE(motion);
    EXPECT_EQ(motion.error().rfind("no_ik_solution", 0), 0U) << motion.error();
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, FailsWithTheCodeOfTheReasonBeforeMoving)
{
    auto arm = armAt(1.54_rad);
    robotik::Robot& robot = arm->robot();
    robotik::Pose goal = robot.requireFramePose(robot.tool());
    goal.position.x += 3.0;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill skill("", goal);
    std::vector<double> const before(robot.joints().positions().begin(),
                                     robot.joints().positions().end());
    EXPECT_EQ(skill.tick(context, 0.01_s), robotik::Status::FAILURE);
    EXPECT_EQ(skill.failure().code, "no_ik_solution");
    for (robotik::JointId id = 0; id < before.size(); ++id)
    {
        EXPECT_DOUBLE_EQ(robot.joints().target(id), before[id]);
    }
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, ALinePlannedBeforeStartsOnlyWhereItWasPlanned)
{
    auto arm = armAt(1.54_rad, true);
    robotik::Robot& robot = arm->robot();
    robotik::Pose goal = robot.requireFramePose(robot.tool());
    goal.position.z -= 0.05;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill skill("", goal);
    robotik::require(skill.plan(robot));
    auto const run = [&]
    {
        skill.reset();
        robotik::Status status = robotik::Status::RUNNING;
        for (int i = 0; i < 1000 && status == robotik::Status::RUNNING; ++i)
        {
            status = skill.tick(context, 0.01_s);
            arm->step(0.01_s);
        }
        return status;
    };
    EXPECT_EQ(run(), robotik::Status::SUCCESS) << skill.failure().why;
    EXPECT_LT(robotik::distance(robot.requireFramePose(robot.tool()).position,
                                goal.position)
                  .value(),
              0.005);

    // The arm is at the end of the line: the same line does not start here.
    double const target = robot.joints().target(1U);
    EXPECT_EQ(run(), robotik::Status::FAILURE);
    EXPECT_EQ(skill.failure().code, "not_at_start");
    EXPECT_DOUBLE_EQ(robot.joints().target(1U), target);

    // Another goal forgets the line. No step plans: the program does it.
    goal.position.z += 0.02;
    skill.setGoal(goal);
    EXPECT_EQ(run(), robotik::Status::FAILURE);
    EXPECT_EQ(skill.failure().code, "not_planned");
    EXPECT_DOUBLE_EQ(robot.joints().target(1U), target);
    robotik::require(skill.plan(robot));
    EXPECT_EQ(run(), robotik::Status::SUCCESS) << skill.failure().why;
    EXPECT_FALSE(skill.plan(
        robot, robotik::JointPosture{ .angles = { { "elbow", 0.1_rad } } }));
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, TheArmGoesDownStraightWithPhysics)
{
    auto arm = armAt(1.54_rad, true);
    robotik::Robot& robot = arm->robot();
    robotik::Pose const start = robot.requireFramePose(robot.tool());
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
        arm->step(0.01_s);
        worst =
            std::max(worst,
                     toSegment(robot.requireFramePose(robot.tool()).position,
                               start.position,
                               goal.position));
    }
    ASSERT_EQ(status, robotik::Status::SUCCESS) << skill.failure().why;
    EXPECT_LT(robotik::distance(robot.requireFramePose(robot.tool()).position,
                                goal.position)
                  .value(),
              0.005);
    // The real arm lags behind its reference: a few millimetres at most.
    EXPECT_LT(worst, 0.005) << "the tool leaves the line by " << worst << " m";
}

// -----------------------------------------------------------------------------
//! Waits for the answer of the thread, as a control loop does between its steps.
static robotik::LinePlanner::Progress answerOf(robotik::LinePlanner& p_planner,
                                               std::uint32_t p_ticket)
{
    using Progress = robotik::LinePlanner::Progress;
    Progress progress = p_planner.poll(p_ticket);
    for (int i = 0; i < 20000 && progress == Progress::WAITING; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        progress = p_planner.poll(p_ticket);
    }
    return progress;
}

// -----------------------------------------------------------------------------
TEST(LinePlanner, GivesTheLineThatTheProgramWouldPlan)
{
    using Progress = robotik::LinePlanner::Progress;
    auto arm = armAt(1.54_rad);
    robotik::Robot& robot = arm->robot();
    robotik::JointSet const& joints = robot.joints();
    robotik::Pose goal = robot.requireFramePose(robot.tool());
    goal.position.z -= 0.05;
    std::size_t const tool = robot.kinematics().frameId(robot.tool());

    robotik::LinePlanner planner(robot);
    EXPECT_EQ(planner.poll(0U), Progress::NONE);
    std::uint32_t const ticket = planner.ask(joints, tool, goal, {});
    ASSERT_NE(ticket, 0U);
    ASSERT_EQ(answerOf(planner, ticket), Progress::READY);
    robotik::MotionPlayer player;
    planner.takeLine(player);

    robotik::Motion const here =
        robotik::require(robotik::planLinearMove(robot,
                                                 robotik::restingState(joints),
                                                 robot.tool(),
                                                 goal,
                                                 robotik::limitsOf(joints)));
    EXPECT_EQ(player.motion().ids, here.ids);
    EXPECT_EQ(player.motion().positions, here.positions);

    // Out of reach: a code, and the planner takes the next question.
    goal.position.x += 3.0;
    std::uint32_t const far = planner.ask(joints, tool, goal, {});
    EXPECT_EQ(planner.poll(ticket), Progress::NONE) << "a later question";
    ASSERT_EQ(answerOf(planner, far), Progress::REFUSED);
    EXPECT_EQ(planner.takeRefusal().code, "no_ik_solution");
    EXPECT_NE(planner.ask(joints, tool, goal, {}), 0U);
}

// -----------------------------------------------------------------------------
TEST(MoveLinearSkill, WaitsAtRestWhileThePlannerOfARealRobotCalculates)
{
    auto arm = armAt(1.54_rad, true);
    robotik::Robot& robot = arm->robot();
    robotik::LinePlanner planner(robot);
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot, &planner };
    robotik::MoveLinearSkill skill;
    skill.prepare(robot);
    auto const run = [&]
    {
        skill.reset();
        robotik::Status status = robotik::Status::RUNNING;
        for (int i = 0; i < 20000 && status == robotik::Status::RUNNING; ++i)
        {
            status = skill.tick(context, 0.01_s);
            arm->step(0.01_s);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return status;
    };
    // The goal is given after the start, as a position that a camera saw. The
    // second one changes the goal: the planner answers again.
    for (double const drop : { 0.05, -0.02 })
    {
        robotik::Pose goal = robot.requireFramePose(robot.tool());
        goal.position.z -= drop;
        skill.setGoal(goal);
        ASSERT_EQ(run(), robotik::Status::SUCCESS) << skill.failure().why;
        EXPECT_LT(
            robotik::distance(robot.requireFramePose(robot.tool()).position,
                              goal.position)
                .value(),
            0.005);
    }

    // A refusal does not move the arm.
    robotik::Pose far = robot.requireFramePose(robot.tool());
    far.position.x += 3.0;
    double const target = robot.joints().target(1U);
    skill.setGoal(far);
    EXPECT_EQ(run(), robotik::Status::FAILURE);
    EXPECT_EQ(skill.failure().code, "no_ik_solution");
    EXPECT_DOUBLE_EQ(robot.joints().target(1U), target);

    // A run cancelled while the thread calculates does not stop the next one.
    far.position.x -= 3.0;
    far.position.z += 0.02;
    skill.setGoal(far);
    skill.reset();
    EXPECT_EQ(skill.tick(context, 0.01_s), robotik::Status::RUNNING);
    skill.cancel(context);
    EXPECT_EQ(run(), robotik::Status::SUCCESS) << skill.failure().why;
}
