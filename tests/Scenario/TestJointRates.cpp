// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Motion/MotionLimits.hpp"
#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

// -----------------------------------------------------------------------------
//! Reads a world from YAML text, with the packs of the repository.
static robotik::Result<robotik::CellDesc> world(char const* p_yaml)
{
    return robotik::readWorld(
        robotik::ConfigNode::parse(p_yaml).take(), ".", testAssets());
}

// -----------------------------------------------------------------------------
TEST(JointRates, WorldFileGivesThemToThePlanner)
{
    auto desc = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    joints:
      joint1: { acceleration: 5.0, jerk: 50.0 }
      joint2: { acceleration: 4.0 }
)");
    ASSERT_TRUE(desc) << desc.error();
    robotik::EntityDesc const& robot = desc.value().entities.at(0);
    EXPECT_DOUBLE_EQ(
        robot.joint_rates.angles.at("joint1").acceleration.value(), 5.0);
    EXPECT_DOUBLE_EQ(robot.joint_rates.angles.at("joint1").jerk.value(), 50.0);

    robotik::StandaloneCell opened =
        robotik::require(robotik::StandaloneCell::open(std::move(desc).take()));
    robotik::JointSet const& joints =
        opened.cell().requireRobot("robot").getJoints();
    robotik::MotionLimits const limits = robotik::limitsOf(joints);
    robotik::JointId const joint1 = joints.require("joint1");
    robotik::JointId const joint2 = joints.require("joint2");
    robotik::JointId const joint3 = joints.require("joint3");
    EXPECT_DOUBLE_EQ(limits.acceleration[joint1], 5.0);
    EXPECT_DOUBLE_EQ(limits.jerk[joint1], 50.0);
    // A jerk not given is derived from the given acceleration.
    EXPECT_DOUBLE_EQ(limits.acceleration[joint2], 4.0);
    EXPECT_DOUBLE_EQ(limits.jerk[joint2],
                     4.0 / robotik::DEFAULT_RISE_TIME.value());
    // Only the estimated joints are listed.
    auto const& estimated = limits.estimated;
    EXPECT_EQ(std::ranges::count(estimated, joint1), 0);
    EXPECT_EQ(std::ranges::count(estimated, joint2), 1);
    EXPECT_EQ(std::ranges::count(estimated, joint3), 1);
}

// -----------------------------------------------------------------------------
TEST(JointRates, WrongValuesAreLoadErrors)
{
    auto const negative = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    joints: { joint1: { acceleration: -1.0 } }
)");
    ASSERT_FALSE(negative);
    EXPECT_NE(negative.error().find("joints.joint1"), std::string::npos)
        << negative.error();
    EXPECT_NE(negative.error().find("positive"), std::string::npos);

    auto const unknown_key = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    joints: { joint1: { speed: 1.0 } }
)");
    ASSERT_FALSE(unknown_key);
    EXPECT_NE(unknown_key.error().find("speed"), std::string::npos)
        << unknown_key.error();

    auto const unknown_joint = world(R"(
id: cell
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
    joints: { elbow: { jerk: 10.0 } }
)");
    ASSERT_FALSE(unknown_joint);
    EXPECT_NE(unknown_joint.error().find("no such moving joint"),
              std::string::npos)
        << unknown_joint.error();
}

// -----------------------------------------------------------------------------
TEST(JointRates, RunReportListsTheEstimatedJoints)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile("doc/tutorials/HelloWorld/scenarios/hello.scenario.yaml"))
            .take();
    // Without the plugin, its metrics are unknown: no assertions here.
    ASSERT_TRUE(robotik::overrideValue(
        source, "scenario.assertions", robotik::ConfigNode()));
    // joint1 gets real values; the five other joints keep the estimate.
    ASSERT_TRUE(robotik::overrideValue(
        source,
        "world.entities.robot.joints.joint1.acceleration",
        robotik::ConfigNode("5.0")));
    ASSERT_TRUE(robotik::overrideValue(
        source,
        "world.entities.robot.joints.joint1.jerk",
        robotik::ConfigNode("50.0")));
    auto opened = robotik::require(robotik::StandaloneSimulation::open(
        robotik::readScenario(source, testAssets()).take()));
    robotik::RunRecord const record =
        robotik::captureRun(opened.simulation(), "default", {});
    EXPECT_EQ(record.estimated_limits,
              (std::vector<std::string>{ "robot.joint2",
                                         "robot.joint3",
                                         "robot.joint4",
                                         "robot.joint5",
                                         "robot.joint6" }));
}
