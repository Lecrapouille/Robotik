// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <limits>
#include <stdexcept>
#include <vector>

// -----------------------------------------------------------------------------
//! A single revolute joint with the given speed ratio.
static robotik::JointSet oneJoint(double p_speed_ratio)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(2.0);
    robotik::Revolute const joint = joints.add("joint", limits);
    joints.getGains(joint.id).kp = 100.0;
    joints.getGains(joint.id).kd = 0.0;
    joints.getGains(joint.id).speed_ratio = p_speed_ratio;
    joints.moveTo(joint.id, 1.0);
    return joints;
}

// -----------------------------------------------------------------------------
TEST(Joints, PositionLoopSlewsTheReference)
{
    // 2 rad/s x 0.5 x 1 ms: the reference moves 1 mrad toward the target.
    robotik::JointSet joints = oneJoint(0.5);
    joints.control(robotik::Seconds(0.001));
    EXPECT_NEAR(joints.getEffort(0), 100.0 * 0.001, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(Joints, InfiniteSpeedRatioAimsAtTheTargetAtOnce)
{
    robotik::JointSet joints =
        oneJoint(std::numeric_limits<double>::infinity());
    joints.control(robotik::Seconds(0.001));
    EXPECT_NEAR(joints.getEffort(0), 100.0, 1e-9);
}

// -----------------------------------------------------------------------------
//! One joint that turns ("elbow") and one that slides ("finger").
static robotik::JointSet turnAndSlide()
{
    robotik::JointSet joints;
    (void)joints.add("elbow", robotik::RevoluteLimits{});
    (void)joints.add("finger", robotik::PrismaticLimits{});
    return joints;
}

// -----------------------------------------------------------------------------
TEST(Joints, MoveToAListGivesEachJointItsTarget)
{
    robotik::JointSet joints = turnAndSlide();
    std::vector<double> const q{ 0.5, 0.02 };
    joints.moveTo(q);
    EXPECT_EQ(joints.getMode(0), robotik::JointMode::Position);
    EXPECT_DOUBLE_EQ(joints.getTarget(0), 0.5);
    EXPECT_DOUBLE_EQ(joints.getTarget(1), 0.02);
    std::vector<double> const short_list{ 0.5 };
    EXPECT_THROW(joints.moveTo(short_list), std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(JointPosture, PostureOfNamesAnglesAndLengths)
{
    robotik::JointSet const joints = turnAndSlide();
    std::vector<double> const q{ 0.5, 0.02 };
    robotik::JointPosture const posture = robotik::postureOf(joints, q);
    ASSERT_EQ(posture.angles.size(), 1U);
    ASSERT_EQ(posture.lengths.size(), 1U);
    EXPECT_DOUBLE_EQ(posture.angles.at("elbow").value(), 0.5);
    EXPECT_DOUBLE_EQ(posture.lengths.at("finger").value(), 0.02);
}

// -----------------------------------------------------------------------------
TEST(Math, DistancesHaveAUnit)
{
    robotik::Vector3 const a(0.0, 0.0, 0.0);
    robotik::Vector3 const b(3.0, 4.0, 12.0);
    EXPECT_DOUBLE_EQ(robotik::distance(a, b).value(), 13.0);
    EXPECT_DOUBLE_EQ(robotik::planarDistance(a, b).value(), 5.0);
    robotik::Pose const from{ a, robotik::Quaternion{} };
    robotik::Pose const to{ b, robotik::Quaternion{} };
    EXPECT_DOUBLE_EQ(robotik::distance(from, to).value(), 13.0);
}

// -----------------------------------------------------------------------------
TEST(Joints, ReachedNeedsTheJointToBeSlow)
{
    // A joint passing through its target at speed has not arrived.
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::JointSet& joints = robot.robot().getJoints();
    joints.moveTo(0, 0.5);
    robot.measureJoint(robot.robot().getJoints().requireRevolute(0),
                       robotik::Radians(0.5),
                       robotik::AngularVelocity(1.0));
    EXPECT_FALSE(joints.hasReached(0, 0.01));
    EXPECT_TRUE(joints.hasReached(0, 0.01, 2.0));
    robot.measureJoint(robot.robot().getJoints().requireRevolute(0),
                       robotik::Radians(0.5),
                       robotik::AngularVelocity(0.01));
    EXPECT_TRUE(joints.hasReached(0, 0.01));
}

//! A hardware-like backend: its clock moves by its own steps, not by the dt
//! asked (here two times faster, or not at all).
class OwnClock final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    explicit OwnClock(double p_rate) : m_rate(p_rate) {}
    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo& /*p_robot*/) override {}
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo& /*p_robot*/) override
    {
        m_time = 0.0;
    }
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo& /*p_robot*/,
               robotik::Seconds p_dt) noexcept override
    {
        m_time += m_rate * p_dt.value();
    }
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& /*p_robot*/) noexcept override {}
    // -----------------------------------------------------------------------------
    [[nodiscard]] std::optional<robotik::Seconds> time() const noexcept override
    {
        return robotik::Seconds(m_time);
    }

private:

    double m_rate;
    double m_time = 0.0;
};

// -----------------------------------------------------------------------------
TEST(Clock, ComesFromTheBackend)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robot.connect(std::make_unique<OwnClock>(2.0));
    robot.activate();
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    EXPECT_NEAR(robot.getTime().value(), 0.04, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(Clock, CountsTheStepsWithoutABackendClock)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robot.activate();
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    EXPECT_NEAR(robot.getTime().value(), 0.02, 1e-12);
}

// ----------------------------------------------------------------------------
TEST(JointPosture, AnAngleOnAJointThatSlidesIsRefused)
{
    using namespace robotik::literals;
    robotik::RobotRuntime runtime(
        assetFile("robotik.robots.generic.scara.scara_robot"));
    // joint1 turns, end_effector slides: each one in its table.
    runtime.hold({ .angles = { { "joint1", 0.4_rad } },
                   .lengths = { { "end_effector", 0.05_m } } });
    robotik::JointSet const& joints = runtime.robot().getJoints();
    EXPECT_NEAR(joints.getPosition(joints.require("joint1")), 0.4, 1e-12);
    EXPECT_NEAR(
        joints.getPosition(joints.require("end_effector")), 0.05, 1e-12);

    EXPECT_THROW(runtime.hold({ .angles = { { "end_effector", 0.1_rad } } }),
                 std::invalid_argument);
    EXPECT_THROW(runtime.hold({ .lengths = { { "joint1", 0.1_m } } }),
                 std::invalid_argument);
}

// ----------------------------------------------------------------------------
TEST(JointPosture, TheUrdfSaysWhichJointsTurnAndWhichSlide)
{
    auto const types =
        robotik::readJointTypes(assetFile("robotik.robots.generic.scara.scara_robot"));
    ASSERT_TRUE(types) << types.error();
    EXPECT_EQ(types.value().at("joint1"), robotik::JointType::Revolute);
    EXPECT_EQ(types.value().at("end_effector"), robotik::JointType::Prismatic);
    EXPECT_FALSE(robotik::readJointTypes("no_such.urdf"));
}

// -----------------------------------------------------------------------------
TEST(JointPosture, ALimitWithoutEffortNamesTheJoint)
{
    // The URDF reader of the kinematics refuses this file with a message that
    // names neither the joint nor the attribute: the load says both.
    auto const types =
        robotik::readJointTypes(repoFile("tests/data/robots/limit_without_effort.urdf"));
    ASSERT_FALSE(types);
    EXPECT_NE(types.error().find("joint 'joint'"), std::string::npos) << types.error();
    EXPECT_NE(types.error().find("velocity and effort"), std::string::npos) << types.error();
}

// -----------------------------------------------------------------------------
TEST(JointPosture, AColladaCollisionMeshNamesTheLink)
{
    // MuJoCo cannot read a COLLADA collision mesh, and its message names no
    // link: the load says which link and what to give instead.
    auto const types =
        robotik::readJointTypes(repoFile("tests/data/robots/collada_collision.urdf"));
    ASSERT_FALSE(types);
    EXPECT_NE(types.error().find("link 'link'"), std::string::npos) << types.error();
    EXPECT_NE(types.error().find("STL or OBJ"), std::string::npos) << types.error();
}
