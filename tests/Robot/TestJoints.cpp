// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "runtime/Robot/JointInternals.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

// -----------------------------------------------------------------------------
//! A single revolute joint with the given speed ratio.
static robotik::JointSet oneJoint(double p_speed_ratio)
{
    robotik::JointSet joints;
    robotik::RevoluteLimits limits;
    limits.velocity = robotik::AngularVelocity(2.0);
    robotik::Revolute const joint =
        robotik::JointInternals::add(joints, "joint", limits);
    joints.gains(joint.id()).kp = 100.0;
    joints.gains(joint.id()).kd = 0.0;
    joints.gains(joint.id()).speed_ratio = p_speed_ratio;
    joints.moveTo(joint.id(), 1.0);
    return joints;
}

// -----------------------------------------------------------------------------
TEST(Joints, PositionLoopSlewsTheReference)
{
    // 2 rad/s x 0.5 x 1 ms: the reference moves 1 mrad toward the target.
    robotik::JointSet joints = oneJoint(0.5);
    robotik::JointInternals::control(joints, robotik::Seconds(0.001));
    EXPECT_NEAR(joints.effort(0), 100.0 * 0.001, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(Joints, AMoveCanBeSlowerThanUsualAndNeverFaster)
{
    auto const effortAfter = [](double p_speed)
    {
        robotik::JointSet joints = oneJoint(0.5);
        joints.moveTo(0, 1.0, p_speed);
        robotik::JointInternals::control(joints, robotik::Seconds(0.001));
        return joints.effort(0);
    };
    EXPECT_NEAR(effortAfter(0.2), 100.0 * 0.0002, 1e-9);
    EXPECT_NEAR(effortAfter(50.0), 100.0 * 0.001, 1e-9) << "2 rad/s x 0.5";
    EXPECT_NEAR(effortAfter(-1.0), 0.0, 1e-9);

    // For this move only.
    robotik::JointSet joints = oneJoint(0.5);
    joints.moveTo(0, 1.0, 0.2);
    joints.moveTo(0, 1.0);
    robotik::JointInternals::control(joints, robotik::Seconds(0.001));
    EXPECT_NEAR(joints.effort(0), 100.0 * 0.001, 1e-9);
}

// -----------------------------------------------------------------------------
TEST(Joints, InfiniteSpeedRatioAimsAtTheTargetAtOnce)
{
    robotik::JointSet joints =
        oneJoint(std::numeric_limits<double>::infinity());
    robotik::JointInternals::control(joints, robotik::Seconds(0.001));
    EXPECT_NEAR(joints.effort(0), 100.0, 1e-9);
}

// -----------------------------------------------------------------------------
//! One joint that turns ("elbow") and one that slides ("finger").
static robotik::JointSet turnAndSlide()
{
    robotik::JointSet joints;
    (void)robotik::JointInternals::add(
        joints, "elbow", robotik::RevoluteLimits{});
    (void)robotik::JointInternals::add(
        joints, "finger", robotik::PrismaticLimits{});
    return joints;
}

// -----------------------------------------------------------------------------
TEST(Joints, MoveToAListGivesEachJointItsTarget)
{
    robotik::JointSet joints = turnAndSlide();
    std::vector<double> const q{ 0.5, 0.02 };
    joints.moveTo(q);
    EXPECT_EQ(joints.mode(0), robotik::JointMode::Position);
    EXPECT_DOUBLE_EQ(joints.target(0), 0.5);
    EXPECT_DOUBLE_EQ(joints.target(1), 0.02);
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
    EXPECT_TRUE(robotik::isNear(a, b, robotik::Length(13.1)));
    EXPECT_FALSE(robotik::isNear(a, b, robotik::Length(12.9)));
}

// -----------------------------------------------------------------------------
TEST(Math, AngleBetweenTwoOrientations)
{
    auto const aboutZ = [](double p_angle)
    {
        return robotik::Quaternion(
            std::cos(p_angle / 2.0), 0.0, 0.0, std::sin(p_angle / 2.0));
    };
    EXPECT_NEAR(
        robotik::angleBetween(aboutZ(0.5), aboutZ(0.2)).value(), 0.3, 1e-12);
    EXPECT_NEAR(
        robotik::angleBetween(aboutZ(0.0), aboutZ(1e-9)).value(), 1e-9, 1e-15);
    // The shorter way: a turn of 350 degrees is one of 10 degrees.
    double const turn = 350.0 * std::acos(-1.0) / 180.0;
    EXPECT_NEAR(robotik::angleBetween(aboutZ(0.0), aboutZ(turn)).value(),
                10.0 * std::acos(-1.0) / 180.0,
                1e-12);
}

// -----------------------------------------------------------------------------
TEST(Joints, ReachedNeedsTheJointToBeSlow)
{
    // A joint passing through its target at speed has not arrived.
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::JointSet& joints = robot.robot().joints();
    joints.moveTo(0, 0.5);
    robotik::RuntimeInternals::measureJoint(
        robot,
        robot.robot().joints().requireRevolute(0),
        robotik::Radians(0.5),
        robotik::AngularVelocity(1.0));
    EXPECT_FALSE(joints.hasReached(0, 0.01));
    EXPECT_TRUE(joints.hasReached(0, 0.01, 2.0));
    robotik::RuntimeInternals::measureJoint(
        robot,
        robot.robot().joints().requireRevolute(0),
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
    void read(robotik::RobotIo& p_io) noexcept override
    {
        p_io.followPositionTargets();
    }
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
    robotik::require(robot.activate());
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    EXPECT_NEAR(robot.time().value(), 0.04, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(Clock, CountsTheStepsWithoutABackendClock)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::require(robot.activate());
    robot.step(robotik::Seconds(0.01));
    robot.step(robotik::Seconds(0.01));
    EXPECT_NEAR(robot.time().value(), 0.02, 1e-12);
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
    robotik::JointSet const& joints = runtime.robot().joints();
    EXPECT_NEAR(joints.position(joints.require("joint1")), 0.4, 1e-12);
    EXPECT_NEAR(joints.position(joints.require("end_effector")), 0.05, 1e-12);

    EXPECT_THROW(runtime.hold({ .angles = { { "end_effector", 0.1_rad } } }),
                 std::invalid_argument);
    EXPECT_THROW(runtime.hold({ .lengths = { { "joint1", 0.1_m } } }),
                 std::invalid_argument);
}

// ----------------------------------------------------------------------------
TEST(JointPosture, SetChoosesTheTableFromTheUnit)
{
    using namespace robotik::literals;
    robotik::JointPosture posture;
    posture.set("elbow", 0.3_rad).set("finger", 0.02_m);
    EXPECT_DOUBLE_EQ(posture.angles.at("elbow").value(), 0.3);
    EXPECT_DOUBLE_EQ(posture.lengths.at("finger").value(), 0.02);
    // A joint is in one table only, with its last value.
    posture.set("elbow", 0.1_m);
    EXPECT_TRUE(posture.angles.empty());
    EXPECT_DOUBLE_EQ(posture.lengths.at("elbow").value(), 0.1);
}

// ----------------------------------------------------------------------------
//! The kinematic model holds plain numbers: 0.1 rad on a joint that slides
//! was read as 10 cm.
TEST(JointPosture, TheKinematicsRefuseAWrongUnit)
{
    using namespace robotik::literals;
    robotik::RobotRuntime runtime(
        assetFile("robotik.robots.generic.cartesian.cartesian_robot"));
    robotik::Robot const& robot = runtime.robot();
    robotik::Pose const start = robot.requireFramePose("link_z");
    robotik::JointPosture good;
    good.set("joint_x", 0.1_m);
    robotik::Pose const moved = robot.requireFramePose("link_z", good);
    EXPECT_NEAR(moved.position.x - start.position.x, 0.1, 1e-12);

    robotik::JointPosture wrong;
    wrong.set("joint_x", 0.1_rad);
    EXPECT_THROW((void)robot.requireFramePose("link_z", wrong),
                 std::invalid_argument);
    EXPECT_THROW((void)robot.inverseKinematics(
                     "link_z", moved, wrong, robotik::IkGoal::Position),
                 std::invalid_argument);

    robotik::RobotRuntime arm(
        assetFile("robotik.robots.generic.arm6.robot_6axis"));
    robotik::JointPosture length;
    length.set("joint1", 0.1_m);
    EXPECT_THROW((void)arm.robot().requireFramePose(arm.robot().tool(), length),
                 std::invalid_argument);
}

// ----------------------------------------------------------------------------
TEST(Joints, AnAxisIsFoundByItsNameOnce)
{
    using namespace robotik::literals;
    robotik::JointSet joints = turnAndSlide();
    robotik::Axis<robotik::Radians> const elbow =
        robotik::require(robotik::axis<robotik::Radians>(joints, "elbow"));
    robotik::Axis<robotik::Length> const finger =
        robotik::require(robotik::axis<robotik::Length>(joints, "finger"));
    elbow.follow(0.3_rad, 0.2_rad_per_s);
    finger.moveTo(0.02_m);
    EXPECT_EQ(joints.mode(elbow.handle().id()), robotik::JointMode::Track);
    EXPECT_DOUBLE_EQ(joints.target(elbow.handle().id()), 0.3);
    EXPECT_DOUBLE_EQ(joints.target(finger.handle().id()), 0.02);

    auto const absent = robotik::axis<robotik::Radians>(joints, "knee");
    ASSERT_FALSE(absent);
    EXPECT_NE(absent.error().find("knee"), std::string::npos);
    EXPECT_FALSE(robotik::axis<robotik::Length>(joints, "elbow"));
}

// ----------------------------------------------------------------------------
TEST(Joints, AHandleCommandsInItsUnit)
{
    using namespace robotik::literals;
    robotik::JointSet joints = turnAndSlide();
    robotik::Revolute const elbow = joints.requireRevolute("elbow");
    robotik::Prismatic const finger = joints.requirePrismatic("finger");
    robotik::Axis(joints, elbow).follow(0.3_rad, 0.2_rad_per_s);
    EXPECT_EQ(joints.mode(elbow.id()), robotik::JointMode::Track);
    EXPECT_DOUBLE_EQ(joints.target(elbow.id()), 0.3);
    EXPECT_DOUBLE_EQ(joints.referenceVelocity(elbow.id()), 0.2);
    robotik::Axis(joints, finger).moveTo(0.02_m);
    robotik::Axis(joints, finger).hold();
    EXPECT_DOUBLE_EQ(joints.target(finger.id()), 0.0);
    robotik::Axis(joints, elbow).release();
    EXPECT_EQ(joints.mode(elbow.id()), robotik::JointMode::Disabled);
    EXPECT_EQ(joints.name(finger), "finger");
    EXPECT_EQ(&joints.gains(finger), &joints.gains(finger.id()));
}

// ----------------------------------------------------------------------------
//! The same index is another joint on another robot.
TEST(Joints, AHandleOfAnotherRobotIsRefused)
{
    using namespace robotik::literals;
    robotik::JointSet left = turnAndSlide();
    robotik::JointSet right = turnAndSlide();
    robotik::Revolute const elbow = left.requireRevolute("elbow");
    EXPECT_THROW(robotik::Axis(right, elbow).moveTo(0.1_rad), std::logic_error);
    EXPECT_THROW((void)right.position(elbow), std::logic_error);
    // A copy has the same joints.
    robotik::JointSet copy = left;
    EXPECT_NO_THROW(robotik::Axis(copy, elbow).moveTo(0.1_rad));
}

// ----------------------------------------------------------------------------
TEST(Joints, AnAxisRefusesAJointOfAnotherRobotAtEachCommand)
{
    using namespace robotik::literals;
    robotik::JointSet left = turnAndSlide();
    robotik::JointSet right = turnAndSlide();
    robotik::Axis const other(left, right.requireRevolute("elbow"));
    EXPECT_THROW(other.moveTo(0.3_rad), std::logic_error);
    EXPECT_THROW(other.follow(0.3_rad, 0.2_rad_per_s), std::logic_error);
    EXPECT_THROW(other.spin(0.2_rad_per_s), std::logic_error);
    EXPECT_THROW(other.push(robotik::Torque(1.0)), std::logic_error);
    EXPECT_THROW(other.hold(), std::logic_error);
    EXPECT_THROW(other.release(), std::logic_error);
}

// ----------------------------------------------------------------------------
//! Only a robot says that a joint turns: an index is not enough.
static_assert(!std::is_constructible_v<robotik::Revolute, robotik::JointId>);
static_assert(!std::is_aggregate_v<robotik::Revolute>);
static_assert(sizeof(robotik::Revolute) <= 8U);

// ----------------------------------------------------------------------------
//! An empty handle never reads outside the arrays, nor writes its message there.
TEST(Joints, AnEmptyHandleIsRefused)
{
    using namespace robotik::literals;
    robotik::JointSet joints = turnAndSlide();
    robotik::Revolute const none{};
    EXPECT_FALSE(static_cast<bool>(none));
    EXPECT_EQ(none.id(), robotik::NO_JOINT);
    EXPECT_THROW((void)joints.position(none), std::logic_error);
    EXPECT_THROW(robotik::Axis(joints, none).moveTo(0.1_rad), std::logic_error);
    EXPECT_THROW(joints.setRateLimits(none,
                                      robotik::AngularAcceleration(-1.0),
                                      robotik::AngularJerk(1.0)),
                 std::logic_error);
}

// ----------------------------------------------------------------------------
//! A learning program opens many robots: a number is not given again.
TEST(Joints, TheNumberOfARobotIsNotUsedAgain)
{
    robotik::JointSet const first = turnAndSlide();
    robotik::Revolute const elbow = first.requireRevolute("elbow");
    for (int i = 0; i < 70000; ++i)
    {
        robotik::JointSet other;
        ASSERT_THROW((void)other.position(elbow), std::logic_error) << i;
    }
}

// ----------------------------------------------------------------------------
TEST(Joints, BindSaysAllThatIsWrong)
{
    robotik::JointSet const joints = turnAndSlide();
    robotik::Revolute elbow;
    robotik::Prismatic finger;
    ASSERT_TRUE(robotik::bindJoints(
        joints, { { "elbow", elbow }, { "finger", finger } }));
    EXPECT_EQ(elbow.id(), 0U);
    EXPECT_EQ(finger.id(), 1U);

    robotik::Revolute wrist;
    robotik::Revolute sliding;
    robotik::Prismatic turning;
    robotik::Result<void> const bound = robotik::bindJoints(
        joints,
        { { "wrist", wrist }, { "finger", sliding }, { "elbow", turning } });
    ASSERT_FALSE(bound);
    EXPECT_EQ(bound.error(),
              "joints that do not fit this robot: 'wrist' (missing), "
              "'finger' (it slides), 'elbow' (it turns)");
    EXPECT_FALSE(static_cast<bool>(turning)) << "no handle is filled";
}

// ----------------------------------------------------------------------------
TEST(JointPosture, TheUrdfSaysWhichJointsTurnAndWhichSlide)
{
    auto const types = robotik::readJointTypes(
        assetFile("robotik.robots.generic.scara.scara_robot"));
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
    auto const types = robotik::readJointTypes(
        repoFile("tests/data/robots/limit_without_effort.urdf"));
    ASSERT_FALSE(types);
    EXPECT_NE(types.error().find("joint 'joint'"), std::string::npos)
        << types.error();
    EXPECT_NE(types.error().find("velocity and effort"), std::string::npos)
        << types.error();
}

// -----------------------------------------------------------------------------
TEST(JointPosture, AColladaCollisionMeshNamesTheLink)
{
    // MuJoCo cannot read a COLLADA collision mesh, and its message names no
    // link: the load says which link and what to give instead.
    auto const types = robotik::readJointTypes(
        repoFile("tests/data/robots/collada_collision.urdf"));
    ASSERT_FALSE(types);
    EXPECT_NE(types.error().find("link 'link'"), std::string::npos)
        << types.error();
    EXPECT_NE(types.error().find("STL or OBJ"), std::string::npos)
        << types.error();
}
