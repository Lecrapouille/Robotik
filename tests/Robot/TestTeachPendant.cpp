// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"
#include "RobotIK/Robot/TeachPendant.hpp"
#include "RobotIK/Robot/Trajectory.hpp"
#include "RobotIK/Robot/TrajectoryPlayer.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The 6-axis arm held at a ready posture, with MuJoCo or without physics.
static robotik::StandaloneRobot readyArm(bool p_physics)
{
    robotik::StandaloneRobot::Setup setup;
    setup.home.angles = { { "joint1", 0.0_rad },  { "joint2", 0.3_rad },
                          { "joint3", 1.3_rad },  { "joint4", 0.0_rad },
                          { "joint5", 1.54_rad }, { "joint6", 0.0_rad } };
    if (!p_physics)
    {
        setup.physics = std::nullopt;
    }
    return robotik::require(
        robotik::StandaloneRobot::open("robotik.robots.generic.arm6.robot_6axis", setup));
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, ReplayReturnsToTheRecordedJoints)
{
    robotik::RobotRuntime runtime(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::Robot& robot = runtime.robot();
    robotik::TeachPendant pendant;

    std::size_t const home = pendant.record(robot, "home", 1.0_s);
    EXPECT_EQ(home, 0U);
    ASSERT_TRUE(
        pendant.jogJoint(robot, robot.getJoints().requireRevolute(0), 0.4_rad));
    EXPECT_NEAR(robot.getJoints().getTarget(0), 0.4, 1e-12);

    robotik::TrajectoryPlayer player;
    ASSERT_TRUE(player.goTo(robot, pendant.getTrajectory(), 0));
    EXPECT_TRUE(player.isPlaying());
    // The waypoint asks 1 s: the move lasts at least that long, longer if
    // the limits of the joint need it.
    player.update(robot, robotik::Seconds(0.5));
    EXPECT_GT(robot.getJoints().getTarget(0), 0.0);
    EXPECT_LT(robot.getJoints().getTarget(0), 0.4);
    EXPECT_TRUE(player.isPlaying());
    player.update(robot, robotik::Seconds(0.49));
    EXPECT_TRUE(player.isPlaying());

    for (int i = 0; i < 1000 && player.isPlaying(); ++i)
    {
        player.update(robot, robotik::Seconds(0.01));
    }
    EXPECT_NEAR(robot.getJoints().getTarget(0), 0.0, 1e-9);
    EXPECT_FALSE(player.isPlaying());
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, ToolJogSolvesInverseKinematics)
{
    robotik::StandaloneRobot arm = readyArm(true);
    robotik::RobotRuntime& runtime = arm.runtime();
    robotik::Robot& robot = arm.robot();

    robotik::Pose const before = robot.requireFramePose(robot.getTool());
    robotik::TeachPendant pendant;
    ASSERT_TRUE(pendant.jogTool(
        robot, { 0.02_m, 0.0_m, 0.0_m }, robotik::Vector3rad::ZERO));
    EXPECT_TRUE(pendant.getError().empty());

    robotik::Seconds const step(0.002);
    runtime.activate();
    for (int i = 0; i < 2000; ++i)
    {
        runtime.step(step);
    }
    robotik::Pose const after = robot.requireFramePose(robot.getTool());
    EXPECT_NEAR(after.position.x, before.position.x + 0.02, 0.01);
    EXPECT_NEAR(after.position.y, before.position.y, 0.01);
    EXPECT_NEAR(after.position.z, before.position.z, 0.01);
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, AnyLinkCanBeTheMovedFrame)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    std::vector<std::string> const links =
        robot.getKinematics().getLinkFrames();
    ASSERT_NE(std::ranges::find(links, "link3"), links.end());

    robotik::TeachPendant pendant;
    EXPECT_EQ(pendant.getFrame(robot), robot.getTool());
    pendant.setFrame("link3");
    EXPECT_EQ(pendant.getFrame(robot), "link3");
    pendant.record(robot, "elbow", 1.0_s);
    robotik::Pose const elbow = robot.requireFramePose("link3");
    robotik::CartesianTrajectory const poses = robotik::require(
        robotik::toCartesian(robot, pendant.getTrajectory(), "link3"));
    EXPECT_NEAR(poses.waypoints[0].pose.position.x, elbow.position.x, 1e-9);
    EXPECT_NEAR(poses.waypoints[0].pose.position.z, elbow.position.z, 1e-9);

    pendant.setFrame({});
    EXPECT_EQ(pendant.getFrame(robot), robot.getTool());
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, ImpossibleMoveOfALinkFailsWithoutCrash)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::TeachPendant pendant;
    pendant.setFrame("link1");
    // link1 only turns about z: it cannot translate along x.
    EXPECT_FALSE(pendant.jogTool(
        robot, { 0.01_m, 0.0_m, 0.0_m }, robotik::Vector3rad::ZERO));
    EXPECT_FALSE(pendant.getError().empty());
    for (robotik::JointId id = 0; id < robot.getJoints().countJoints(); ++id)
    {
        EXPECT_TRUE(std::isfinite(robot.getJoints().getTarget(id)));
    }
    // A rotation about z is possible.
    EXPECT_TRUE(pendant.jogTool(
        robot, robotik::Vector3m::ZERO, { 0.0_rad, 0.0_rad, 0.1_rad }));
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, AxesFollowTheJointsAboveTheFrame)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::Kinematics const& kinematics = robot.getKinematics();
    EXPECT_EQ(kinematics.requireChainDofs("link1"), 1U);
    EXPECT_EQ(kinematics.requireChainDofs("link3"), 3U);
    EXPECT_GE(kinematics.requireChainDofs(robot.getTool()), 6U);

    robotik::TeachPendant pendant;
    std::array<bool, 6> const tool = pendant.getJogAxes(robot);
    EXPECT_EQ(std::ranges::count(tool, true), 6);

    // link1 turns about z only.
    pendant.setFrame("link1");
    std::array<bool, 6> const shoulder = pendant.getJogAxes(robot);
    EXPECT_EQ(shoulder,
              (std::array<bool, 6>{ false, false, false, false, false, true }));
    EXPECT_EQ(pendant.getJogGoal(robot, true), robotik::IkGoal::Orientation);
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, ALinkWithFewJointsMovesItsPositionAlone)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::TeachPendant pendant;
    pendant.setFrame("link3");
    // joint3 turns about the origin of link3: two joints move it, on a
    // sphere about the shoulder. X is mostly reachable, Z is not.
    std::array<bool, 6> const elbow = pendant.getJogAxes(robot);
    EXPECT_TRUE(elbow[0]);
    EXPECT_FALSE(elbow[2]);
    EXPECT_EQ(pendant.getJogGoal(robot, false), robotik::IkGoal::Position);

    robotik::Pose const before = robot.requireFramePose("link3");
    robotik::Pose target = before;
    target.position.x -= 0.02;
    std::optional<std::vector<double>> const solution =
        robot.inverseKinematics("link3", target, robotik::IkGoal::Position);
    ASSERT_TRUE(solution.has_value());
    EXPECT_TRUE(pendant.jogTool(
        robot, { -0.02_m, 0.0_m, 0.0_m }, robotik::Vector3rad::ZERO));
    // Out of the sphere: the closest point, not a failure.
    EXPECT_TRUE(pendant.jogTool(
        robot, { 0.02_m, 0.0_m, 0.0_m }, robotik::Vector3rad::ZERO));
    EXPECT_FALSE(pendant.jogTool(
        robot, { 0.0_m, 0.0_m, 0.02_m }, robotik::Vector3rad::ZERO));
    EXPECT_FALSE(pendant.getError().empty());
}

// -----------------------------------------------------------------------------
// The search of the control cycle (handle, memory of the caller) finds the
// same joint values as the search by name, and refuses memory of a wrong size.
TEST(Kinematics, TheSearchWithoutAllocationFindsTheSameJoints)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::Kinematics const& kinematics = robot.getKinematics();

    robotik::Pose target = robot.requireFramePose("link6");
    target.position.x -= 0.03;
    target.position.z += 0.02;
    std::optional<std::vector<double>> const by_name =
        kinematics.solveIK("link6", target, kinematics.getConfiguration());
    ASSERT_TRUE(by_name.has_value());

    std::size_t const frame = kinematics.getFrameId("link6");
    std::vector<double> solution(kinematics.countQ(), 0.0);
    ASSERT_TRUE(kinematics.solveIK(
        frame, target, kinematics.getConfiguration(), solution));
    ASSERT_EQ(solution.size(), by_name->size());
    for (std::size_t i = 0; i < solution.size(); ++i)
    {
        EXPECT_NEAR(solution[i], (*by_name)[i], 1e-9);
    }

    std::vector<double> too_short(kinematics.countQ() - 1U, 0.0);
    EXPECT_FALSE(kinematics.solveIK(
        frame, target, kinematics.getConfiguration(), too_short));

    // The pose of a link found once is the pose found by name.
    robotik::LinkRef const link = robot.requireLink("link6");
    robotik::Pose const pose = robot.getFramePose(link);
    robotik::Pose const named = robot.requireFramePose("link6");
    EXPECT_NEAR(pose.position.x, named.position.x, 1e-12);
    EXPECT_NEAR(pose.position.y, named.position.y, 1e-12);
    EXPECT_NEAR(pose.position.z, named.position.z, 1e-12);
}

// -----------------------------------------------------------------------------
// The example of the TeachPendant class comment.
TEST(TeachPendant, HeaderExampleTeachesAndReplaysTwoPositions)
{
    robotik::StandaloneRobot arm = readyArm(true);
    robotik::RobotRuntime& runtime = arm.runtime();
    robotik::Robot& robot = arm.robot();
    robotik::Revolute const wrist = robot.getJoints().requireRevolute("joint6");
    robotik::Seconds const dt(0.002);

    robotik::TeachPendant pendant;
    ASSERT_TRUE(pendant.jogTool(
        robot, { 0.0_m, 0.0_m, 0.01_m }, robotik::Vector3rad::ZERO));
    for (int i = 0; i < 1000; ++i)
    {
        runtime.step(dt);
    }
    pendant.record(robot, "above", 2.0_s);
    ASSERT_TRUE(pendant.jogJoint(robot, wrist, 0.2_rad));
    for (int i = 0; i < 1000; ++i)
    {
        runtime.step(dt);
    }
    pendant.record(robot, "turned", 1.0_s);
    ASSERT_EQ(pendant.getTrajectory().waypoints.size(), 2U);

    robotik::TrajectoryPlayer player;
    ASSERT_TRUE(player.play(robot, pendant.getTrajectory(), true));
    EXPECT_EQ(player.getTargetIndex(), 0);
    for (int i = 0; i < 1600 && player.isPlaying(); ++i) // 2 s + 1 s + a bit
    {
        player.update(robot, dt);
        runtime.step(dt);
    }
    EXPECT_TRUE(player.isPlaying()); // the loop never ends by itself
    player.stop(robot);
    EXPECT_FALSE(player.isPlaying());
    EXPECT_EQ(player.getTargetIndex(), -1);
}

// -----------------------------------------------------------------------------
TEST(TeachPendant, AWaypointOfOtherJointsIsRefusedWithTheSameCount)
{
    // Two arms with six joints each, but named joint1.. and joint_1..: the
    // angles of one mean nothing on the other.
    robotik::RobotRuntime first(assetFile("robotik.robots.generic.arm6.robot_6axis"));
    robotik::RobotRuntime second(assetFile("robotik.robots.abb.irb2400"));
    ASSERT_EQ(first.robot().getJoints().countJoints(),
              second.robot().getJoints().countJoints());
    robotik::TeachPendant pendant;
    (void)pendant.record(first.robot(), "home", 1.0_s);
    EXPECT_EQ(pendant.getTrajectory().waypoints[0].posture.angles.size(), 6U);
    EXPECT_TRUE(
        pendant.getTrajectory().waypoints[0].posture.angles.contains("joint1"));

    robotik::TrajectoryPlayer player;
    EXPECT_TRUE(player.goTo(first.robot(), pendant.getTrajectory(), 0));
    player.stop(first.robot());
    EXPECT_FALSE(player.goTo(second.robot(), pendant.getTrajectory(), 0));
    EXPECT_FALSE(player.isPlaying());
    EXPECT_FALSE(player.getError().empty());
}

// -----------------------------------------------------------------------------
//! The commanded joints of @p_robot, as a posture.
static robotik::JointPosture commanded(robotik::Robot const& p_robot)
{
    robotik::JointPosture posture;
    robotik::JointSet const& joints = p_robot.getJoints();
    for (robotik::JointId id = 0; id < joints.countJoints(); ++id)
    {
        posture.angles[p_robot.getModel().joints[id]] =
            robotik::Radians(joints.getTarget(id));
    }
    return posture;
}

// -----------------------------------------------------------------------------
TEST(Trajectory, CartesianAndBackKeepsTheTaughtShape)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::TeachPendant pendant;
    pendant.record(robot, "ready");
    robotik::JointTrajectory taught = pendant.getTrajectory();
    taught.waypoints.push_back(taught.waypoints[0]);
    taught.waypoints[1].label = "turned";
    taught.waypoints[1].posture.angles["joint1"] = 0.4_rad;

    robotik::CartesianTrajectory const poses =
        robotik::require(robotik::toCartesian(robot, taught));
    EXPECT_EQ(poses.frame, robot.getId());
    ASSERT_EQ(poses.waypoints.size(), 2U);
    ASSERT_TRUE(poses.waypoints[1].seed.has_value());
    EXPECT_EQ(robotik::toPoses(poses).size(), 2U);

    // The seeds bring the inverse kinematics back to the same joints.
    robotik::JointTrajectory const back =
        robotik::require(robotik::toJoint(robot, poses));
    ASSERT_EQ(back.waypoints.size(), 2U);
    EXPECT_EQ(back.waypoints[1].label, "turned");
    for (auto const& [name, angle] : taught.waypoints[1].posture.angles)
    {
        EXPECT_NEAR(back.waypoints[1].posture.angles.at(name).value(),
                    angle.value(),
                    1e-3)
            << name;
    }

    // Poses of another frame must be moved into the base first.
    robotik::CartesianTrajectory elsewhere = poses;
    elsewhere.frame = "table";
    EXPECT_FALSE(robotik::toJoint(robot, elsewhere));
    // A joint the robot does not have is an error, not a crash.
    taught.waypoints[0].posture.angles["no_such_joint"] = 0.1_rad;
    EXPECT_FALSE(robotik::toCartesian(robot, taught));
}

// -----------------------------------------------------------------------------
TEST(TrajectoryPlayer, LinearPathKeepsTheToolOnTheLine)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    std::string const& tool = robot.getTool();
    robotik::Pose const start = robot.requireFramePose(tool);
    robotik::Pose end = start;
    end.position.x += 0.05;
    end.position.z -= 0.05;

    robotik::CartesianTrajectory line;
    line.frame = robot.getId();
    line.path = robotik::CartesianTrajectory::Path::Linear;
    line.waypoints.push_back({ "end", end, std::nullopt, 1.0_s });

    robotik::TrajectoryPlayer player;
    ASSERT_TRUE(player.play(robot, line, false)) << player.getError();
    double worst = 0.0;
    robotik::Vector3 const direction =
        (end.position - start.position) * (1.0 / robotik::norm(end.position - start.position));
    for (int i = 0; i < 100 && player.isPlaying(); ++i)
    {
        player.update(robot, 0.01_s);
        robotik::Vector3 const at =
            robot.requireFramePose(tool, commanded(robot)).position;
        robotik::Vector3 const offset = at - start.position;
        double const along = compages::vector::dot(offset, direction);
        worst = std::max(worst, robotik::norm(offset - direction * along));
    }
    EXPECT_FALSE(player.isPlaying()) << player.getError();
    EXPECT_LT(worst, 1e-3);
    robotik::Vector3 const reached =
        robot.requireFramePose(tool, commanded(robot)).position;
    EXPECT_LT(robotik::norm(reached - end.position), 1e-3);
}

// -----------------------------------------------------------------------------
TEST(TrajectoryPlayer, AMoveWithoutDurationUsesTheSpeedLimits)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::JointTrajectory move;
    move.waypoints.push_back(
        { "turn", { .angles = { { "joint1", 0.5_rad } } }, std::nullopt });
    robotik::TrajectoryPlayer player;
    ASSERT_TRUE(player.play(robot, move, false));
    double time = 0.0;
    while (player.isPlaying() && time < 60.0)
    {
        player.update(robot, 0.01_s);
        time += 0.01;
    }
    EXPECT_FALSE(player.isPlaying());
    EXPECT_NEAR(robot.getJoints().getTarget(0), 0.5, 1e-9);
    // The other joints keep their value.
    EXPECT_NEAR(robot.getJoints().getTarget(1), 0.3, 1e-9);
    EXPECT_GE(time, robotik::TrajectoryPlayer::MIN_DURATION.value());
}

// -----------------------------------------------------------------------------
TEST(TrajectoryPlayer, AWaypointOutOfReachIsRefusedBeforeTheRobotMoves)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    std::string const& tool = robot.getTool();
    robotik::Pose near = robot.requireFramePose(tool);
    near.position.x += 0.02;
    robotik::Pose far = near;
    far.position.x += 50.0; // far beyond the arm

    robotik::CartesianTrajectory path;
    path.frame = robot.getId();
    path.waypoints.push_back({ "near", near, std::nullopt, 0.5_s });
    path.waypoints.push_back({ "far", far, std::nullopt, 0.5_s });
    robotik::JointPosture const before = commanded(robot);

    robotik::TrajectoryPlayer player;
    EXPECT_FALSE(player.play(robot, path, false));
    EXPECT_FALSE(player.isPlaying());
    EXPECT_NE(player.getError().find("waypoint 1"), std::string::npos) << player.getError();
    EXPECT_EQ(commanded(robot).angles, before.angles) << "the robot did not move";
}

// -----------------------------------------------------------------------------
TEST(TrajectoryPlayer, ALoopGoesBackToTheFirstWaypointAndOn)
{
    robotik::StandaloneRobot arm = readyArm(false);
    robotik::Robot& robot = arm.robot();
    robotik::JointTrajectory move;
    move.waypoints.push_back({ "a", { .angles = { { "joint1", 0.2_rad } } }, 0.1_s });
    move.waypoints.push_back({ "b", { .angles = { { "joint1", 0.4_rad } } }, 0.1_s });
    robotik::TrajectoryPlayer player;
    ASSERT_TRUE(player.play(robot, move, true)) << player.getError();
    std::vector<int> visited{ player.getTargetIndex() };
    for (int i = 0; i < 400 && visited.size() < 5U; ++i)
    {
        player.update(robot, 0.01_s);
        if (player.getTargetIndex() != visited.back())
        {
            visited.push_back(player.getTargetIndex());
        }
    }
    EXPECT_EQ(visited, (std::vector<int>{ 0, 1, 0, 1, 0 }));
    EXPECT_TRUE(player.isPlaying());
}
