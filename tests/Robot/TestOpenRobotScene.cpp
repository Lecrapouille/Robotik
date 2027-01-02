// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include <memory>
#include <type_traits>

// Move the owner without moving the scene or its entities.
static_assert(
    std::is_same_v<decltype(robotik::RobotScene::open("arm.urdf")),
                   robotik::Result<std::unique_ptr<robotik::RobotScene>>>);
static_assert(!std::is_copy_constructible_v<robotik::RobotScene>);
static_assert(!std::is_move_constructible_v<robotik::Simulation>);
static_assert(!std::is_copy_constructible_v<robotik::Simulation>);

// -----------------------------------------------------------------------------
TEST(OpenRobotScene, MovesAJointInAFewLines)
{
    auto arm = robotik::require(robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string()));
    robotik::JointSet& joints = arm->robot().joints();
    robotik::Revolute const joint = joints.requireRevolute("joint2");
    robotik::Axis(joints, joint).moveTo(robotik::Radians(0.3));
    EXPECT_EQ(arm->run(robotik::Seconds(4.0)),
              robotik::RobotRuntime::StepStatus::OK);
    EXPECT_NEAR(joints.position(joint).value(), 0.3, 0.02);
    EXPECT_NEAR(arm->runtime().time().value(), 4.0, 1e-9);
}

namespace
{
//! A motor driver whose link the test cuts.
class LostLinkDriver final: public robotik::RobotBackend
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
    // -----------------------------------------------------------------------------
    [[nodiscard]] Health health() const noexcept override
    {
        return link ? Health{} : Health{ false, "link lost" };
    }

    bool link = true;
};
} // namespace

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, StepSaysALostLinkAndABadPeriod)
{
    LostLinkDriver* driver = nullptr;
    auto arm = robotik::require(robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string(),
        { .backend =
              [&driver](std::filesystem::path const&, robotik::ToolMount const&)
          {
              auto owned = std::make_unique<LostLinkDriver>();
              driver = owned.get();
              return owned;
          } }));
    ASSERT_NE(driver, nullptr);
    using Status = robotik::RobotRuntime::StepStatus;
    EXPECT_EQ(arm->step(robotik::Seconds(0.01)), Status::OK);
    driver->link = false;
    EXPECT_EQ(arm->step(robotik::Seconds(0.01)), Status::UNHEALTHY);
    EXPECT_STREQ(arm->runtime().health().why, "link lost");
    EXPECT_EQ(arm->step(robotik::Seconds(-1.0)), Status::INVALID_PERIOD);
}

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, MissingModelIsAMessageNotAnException)
{
    auto missing =
        robotik::RobotScene::open("robotik.robots.generic.arm6.no_such_robot");
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.error().find("no_such_robot"), std::string::npos);
}

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, ResolvedLinkGivesTheSamePoseAsItsName)
{
    auto arm = robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string(),
        { .physics = std::nullopt });
    ASSERT_TRUE(arm) << arm.error();
    robotik::JointSet& joints = arm.value()->robot().joints();
    robotik::Axis(joints, joints.requireRevolute("joint2"))
        .moveTo(robotik::Radians(0.5));
    arm.value()->runtime().step(robotik::Seconds(0.01));

    robotik::LinkRef const wrist = arm.value()->robot().requireLink("link6");
    robotik::Pose const by_name =
        arm.value()->robot().requireWorldPose(std::string("link6"));
    robotik::Pose const by_ref = arm.value()->robot().worldPose(wrist);
    EXPECT_DOUBLE_EQ(by_ref.position.x, by_name.position.x);
    EXPECT_DOUBLE_EQ(by_ref.position.z, by_name.position.z);
    robotik::Pose const base =
        arm.value()->robot().worldPose(arm.value()->robot().requireLink(""));
    EXPECT_DOUBLE_EQ(base.position.z,
                     arm.value()->robot().base().pose.position.z);
    EXPECT_THROW((void)arm.value()->robot().requireLink("no_such_link"),
                 std::invalid_argument);
}

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, LinkOfAnotherRobotIsAMistakeInTheCode)
{
    std::string const urdf =
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string();
    auto left = robotik::RobotScene::open(urdf, { .physics = std::nullopt });
    auto right = robotik::RobotScene::open(urdf, { .physics = std::nullopt });
    ASSERT_TRUE(left) << left.error();
    ASSERT_TRUE(right) << right.error();

    // The same model file and frame number still refer to different robots.
    // Reject a handle owned by the other robot.
    robotik::LinkRef const wrist = left.value()->robot().requireLink("link6");
    EXPECT_THROW((void)right.value()->robot().worldPose(wrist),
                 std::logic_error);
    EXPECT_THROW((void)left.value()->robot().worldPose(robotik::LinkRef{}),
                 std::logic_error);

    // The model is built once: the handle stays good after a reset.
    left.value()->runtime().reset();
    EXPECT_NO_THROW((void)left.value()->robot().worldPose(wrist));
}

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, SkillsReadTheEstimatedBaseSensorsTheTrueOne)
{
    auto arm = robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string(),
        { .physics = std::nullopt });
    ASSERT_TRUE(arm) << arm.error();
    robotik::RobotRuntime& robot = arm.value()->runtime();
    robotik::LinkRef const wrist = robot.robot().requireLink("link6");
    robotik::BaseState moved;
    moved.pose.position = robotik::Vector3(1.0, 0.0, 0.0);

    // The mock: the estimate follows the truth.
    EXPECT_EQ(robot.localization(), robotik::LocalizationFidelity::Truth);
    robot.measureBase(moved);
    EXPECT_DOUBLE_EQ(robot.robot().base().pose.position.x, 1.0);
    // An estimate changes nothing: the skills keep the truth.
    robotik::BaseState ignored = moved;
    ignored.pose.position.x = 5.0;
    robot.estimateBase(ignored);
    EXPECT_DOUBLE_EQ(robot.robot().base().pose.position.x, 1.0);

    // A localization of the plugin: the truth moves, the estimate waits.
    robot.setLocalization(robotik::LocalizationFidelity::Plugin);
    moved.pose.position.x = 2.0;
    robot.measureBase(moved);
    EXPECT_DOUBLE_EQ(robot.trueBase().pose.position.x, 2.0);
    EXPECT_DOUBLE_EQ(robot.robot().base().pose.position.x, 1.0);

    robotik::BaseState estimate = moved;
    estimate.pose.position.x = 1.9;
    robot.estimateBase(estimate);
    EXPECT_NEAR(robot.trueWorldPose(wrist).position.x -
                    robot.robot().worldPose(wrist).position.x,
                0.1,
                1e-12);

    // A reset puts both at the start pose.
    robot.reset();
    EXPECT_DOUBLE_EQ(robot.robot().base().pose.position.x, 0.0);
    EXPECT_DOUBLE_EQ(robot.trueBase().pose.position.x, 0.0);
}

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, AToolIsMountedTheSameWayInEveryPart)
{
    using namespace robotik::literals;
    // Use the same ToolMount to attach the gripper in geometry calculations,
    // the view and MuJoCo. Its finger joints become robot joints. Its tcp
    // becomes the working reference frame. The physics includes the gripper at
    // each step.
    auto arm = robotik::RobotScene::open(
        "robotik.robots.generic.arm6.robot_6axis",
        { .tool = { .urdf = assetFile("robotik.tools.gripper") } });
    ASSERT_TRUE(arm) << arm.error();
    robotik::Robot const& robot = arm.value()->robot();
    EXPECT_EQ(robot.joints().countJoints(), 8U);
    EXPECT_EQ(robot.tool(), "tcp");
    EXPECT_NE(arm.value()->runtime().physics(), nullptr);
    arm.value()->runtime().step(0.01_s);

    // A flange that the robot does not have is a message, not a crash.
    auto wrong = robotik::RobotScene::open(
        "robotik.robots.generic.arm6.robot_6axis",
        { .tool = { .urdf = assetFile("robotik.tools.gripper"),
                    .flange = "no_such_link" } });
    ASSERT_FALSE(wrong);
    EXPECT_NE(wrong.error().find("no_such_link"), std::string::npos);
}

// ----------------------------------------------------------------------------
TEST(OpenSimulation, TheToolMountComesFromTheAttachBlock)
{
    robotik::CellDesc world;
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    robotik::EntityDesc drill;
    drill.id = "drill";
    drill.type = robotik::EntityDesc::Type::Tool;
    drill.model = "drill.urdf";
    drill.attach = robotik::Attachment{ "arm", "link6", "", {} };
    world.entities = { arm, drill };

    robotik::ToolMount const mount = robotik::toolMountOf(world, "arm");
    EXPECT_EQ(mount.urdf, "drill.urdf");
    EXPECT_EQ(mount.flange, "link6");     // from attach.parent: arm.link6
    EXPECT_EQ(mount.mount, "tool_mount"); // no attach.frame: the default
    EXPECT_FALSE(robotik::hasTool(robotik::toolMountOf(world, "nobody")));
}

// ----------------------------------------------------------------------------
TEST(OpenSimulation, AMissingScenarioFileIsAMessage)
{
    auto const opened = robotik::Simulation::open(
        std::filesystem::path("no_such_dir/no_such.scenario.yaml"));
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("no_such.scenario.yaml"), std::string::npos)
        << opened.error();
}
