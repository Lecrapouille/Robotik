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
#include "RobotIK/Robot/Motion/Motion.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <algorithm>
#include <limits>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The arm with six joints and its physics, at a posture of work.
static robotik::StandaloneRobot readyArm()
{
    robotik::StandaloneRobot::Setup setup;
    setup.home.angles = { { "joint1", 0.0_rad },  { "joint2", 0.3_rad },
                          { "joint3", 1.3_rad },  { "joint4", 0.0_rad },
                          { "joint5", 1.54_rad }, { "joint6", 0.0_rad } };
    return robotik::require(robotik::StandaloneRobot::open(
        "robotik.robots.generic.arm6.robot_6axis", setup));
}

// -----------------------------------------------------------------------------
//! What a run through a corner gives.
struct Corner
{
    double time = 0.0;     //!< Time to the end of the second move (s).
    double closest = 1e9;  //!< Closest distance of the tool to the corner.
    double handover = 0.0; //!< Largest reference speed when B starts.
};

// -----------------------------------------------------------------------------
//! Moves the tool to a corner A with a zone, then to B; both joint moves.
static Corner throughCorner(robotik::Length p_zone)
{
    robotik::StandaloneRobot arm = readyArm();
    robotik::Robot& robot = arm.robot();
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    robotik::Pose a = start;
    a.position.x += 0.1;
    robotik::Pose b = a;
    b.position.y += 0.1;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveTCPSkill first("", a);
    first.setZone(p_zone);
    robotik::MoveTCPSkill second("", b);

    Corner corner;
    robotik::MoveTCPSkill* skill = &first;
    for (int i = 0; i < 2000; ++i)
    {
        robotik::Status const status = skill->tick(context, 0.01_s);
        EXPECT_NE(status, robotik::Status::FAILURE) << skill->failure().why;
        arm.step(0.01_s);
        corner.time += 0.01;
        corner.closest = std::min(
            corner.closest,
            robotik::distance(robot.requireFramePose(robot.getTool()).position,
                              a.position)
                .value());
        if (status != robotik::Status::SUCCESS)
        {
            continue;
        }
        if (skill == &second)
        {
            return corner;
        }
        for (robotik::JointId id = 0; id < robot.getJoints().countJoints();
             ++id)
        {
            corner.handover =
                std::max(corner.handover,
                         std::abs(robot.getJoints().getReferenceVelocity(id)));
        }
        skill = &second;
    }
    ADD_FAILURE() << "the moves did not end";
    return corner;
}

// -----------------------------------------------------------------------------
TEST(Blend, AZoneCutsTheCornerWithoutAStop)
{
    Corner const exact = throughCorner(0.0_m);
    Corner const blended = throughCorner(0.03_m);

    // Without a zone the arm stops at the corner; with one, it hands over
    // its speed to the next move, and the two moves end sooner.
    EXPECT_LT(exact.handover, 1e-6);
    EXPECT_GT(blended.handover, 0.01);
    EXPECT_LT(blended.time, exact.time);
    // The tool passes within the zone of the corner.
    EXPECT_LT(blended.closest, 0.03);
}

// -----------------------------------------------------------------------------
//! Distance from @p_point to the segment from @p_a to @p_b.
static double toSegment(robotik::Vector3 const& p_point,
                        robotik::Vector3 const& p_a,
                        robotik::Vector3 const& p_b)
{
    robotik::Vector3 const ab = p_b - p_a;
    double const u = std::clamp(compages::vector::dot(p_point - p_a, ab) /
                                    compages::vector::dot(ab, ab),
                                0.0,
                                1.0);
    return (p_point - (p_a + ab * u)).norm();
}

// -----------------------------------------------------------------------------
//! Two straight lines through a corner: start to A with a zone, A to B.
static Corner throughLines(robotik::Length p_zone, double& p_deviation)
{
    robotik::StandaloneRobot arm = readyArm();
    robotik::Robot& robot = arm.robot();
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    robotik::Pose a = start;
    a.position.x += 0.1;
    robotik::Pose b = a;
    b.position.y += 0.1;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill first("", a);
    first.setZone(p_zone);
    robotik::MoveLinearSkill second("", b);

    Corner corner;
    p_deviation = 0.0;
    robotik::MoveLinearSkill* skill = &first;
    for (int i = 0; i < 2000; ++i)
    {
        robotik::Status const status = skill->tick(context, 0.01_s);
        EXPECT_NE(status, robotik::Status::FAILURE) << skill->failure().why;
        if (status == robotik::Status::FAILURE)
        {
            return corner;
        }
        arm.step(0.01_s);
        corner.time += 0.01;
        robotik::Vector3 const tool =
            robot.requireFramePose(robot.getTool()).position;
        corner.closest = std::min(corner.closest,
                                  robotik::distance(tool, a.position).value());
        p_deviation =
            std::max(p_deviation,
                     std::min(toSegment(tool, start.position, a.position),
                              toSegment(tool, a.position, b.position)));
        if (status != robotik::Status::SUCCESS)
        {
            continue;
        }
        if (skill == &second)
        {
            return corner;
        }
        for (robotik::JointId id = 0; id < robot.getJoints().countJoints();
             ++id)
        {
            corner.handover =
                std::max(corner.handover,
                         std::abs(robot.getJoints().getReferenceVelocity(id)));
        }
        skill = &second;
    }
    ADD_FAILURE() << "the moves did not end";
    return corner;
}

// -----------------------------------------------------------------------------
TEST(Blend, TwoLinesWithAZoneTurnByAnArc)
{
    double exact_deviation = 0.0;
    double blended_deviation = 0.0;
    Corner const exact = throughLines(0.0_m, exact_deviation);
    Corner const blended = throughLines(0.03_m, blended_deviation);

    // The second line starts at the speed of the first one: no stop.
    EXPECT_LT(exact.handover, 1e-6);
    EXPECT_GT(blended.handover, 0.01);
    EXPECT_LT(blended.time, exact.time);
    // The arc cuts the corner, close to the two lines.
    EXPECT_LT(blended.closest, 0.03);
    EXPECT_GT(blended.closest, 0.001);
    EXPECT_LT(exact_deviation, 0.005);
    EXPECT_LT(blended_deviation, 0.03);
}

// -----------------------------------------------------------------------------
//! Runs @p_skill until it ends.
static robotik::Status runSkill(robotik::Skill& p_skill,
                                robotik::RobotContext& p_context,
                                robotik::StandaloneRobot& p_arm)
{
    robotik::Status status = robotik::Status::RUNNING;
    for (int i = 0; i < 1000 && status == robotik::Status::RUNNING; ++i)
    {
        status = p_skill.tick(p_context, 0.01_s);
        p_arm.step(0.01_s);
    }
    return status;
}

// -----------------------------------------------------------------------------
TEST(Blend, ALineAfterAFastJointMoveIsRefused)
{
    robotik::StandaloneRobot arm = readyArm();
    robotik::Robot& robot = arm.robot();
    robotik::Pose a = robot.requireFramePose(robot.getTool());
    a.position.x += 0.1;
    robotik::Pose b = a;
    b.position.z -= 0.05;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveTCPSkill first("", a);
    first.setZone(0.03_m);
    ASSERT_EQ(runSkill(first, context, arm), robotik::Status::SUCCESS);

    // The joint move leaves the tool (about 0.17 m/s) faster than this
    // line allows.
    robotik::MotionLimits limits = robotik::limitsOf(robot.getJoints());
    limits.tool_speed = robotik::LinearVelocity(0.1);
    robotik::MoveLinearSkill line("", b, limits);
    EXPECT_EQ(line.tick(context, 0.01_s), robotik::Status::FAILURE);
    EXPECT_EQ(line.failure().code, "moving_start") << line.failure().why;
    EXPECT_NE(line.failure().why.find("faster"), std::string::npos)
        << line.failure().why;
}

// -----------------------------------------------------------------------------
TEST(Blend, ALineBackwardsAfterAZoneIsRefused)
{
    robotik::StandaloneRobot arm = readyArm();
    robotik::Robot& robot = arm.robot();
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    robotik::Pose a = start;
    a.position.x += 0.1;
    robotik::Beliefs beliefs;
    robotik::RobotContext context{ { beliefs }, robot };
    robotik::MoveLinearSkill first("", a);
    first.setZone(0.03_m);
    ASSERT_EQ(runSkill(first, context, arm), robotik::Status::SUCCESS);

    // Back to the start: the tool would have to turn around.
    robotik::MoveLinearSkill back("", start);
    EXPECT_EQ(back.tick(context, 0.01_s), robotik::Status::FAILURE);
    EXPECT_EQ(back.failure().code, "moving_start");
}
