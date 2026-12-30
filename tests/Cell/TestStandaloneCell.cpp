// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <memory>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The 6-axis arm and a free cube 1 m above the floor, rigid physics.
static robotik::CellDesc armAndCube()
{
    return robotik::require(robotik::parseWorld(R"(
        physics: { fidelity: rigid }
        floor: true
        entities:
          - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
          - id: cube
            type: body
            physics: free
            mass: 0.1
            shape: { type: box, size: [0.04, 0.04, 0.04] }
            pose: { position: [1.0, 0.0, 1.0] }
    )"));
}

// ----------------------------------------------------------------------------
TEST(StandaloneCell, RobotsAndObjectsMoveWithoutAJob)
{
    robotik::StandaloneCell opened =
        robotik::require(robotik::StandaloneCell::open(armAndCube()));
    robotik::RoboticCell& cell = opened.cell();
    robotik::JointSet& joints = cell.robot().getJoints();
    robotik::Revolute const joint = joints.requireRevolute("joint2");
    joints.moveTo(joint, 0.3_rad);
    opened.run(3.0_s);
    // The physics moved the arm and dropped the cube; no skill ran.
    EXPECT_NEAR(joints.getPosition(joint).value(), 0.3, 0.02);
    EXPECT_NEAR(cell.requirePose("cube").position.z, 0.02, 0.005); // on the floor
    EXPECT_NEAR(cell.time().value(), 3.0, 1e-6);
}

// ----------------------------------------------------------------------------
TEST(StandaloneCell, AWorldTextNamesItsMistake)
{
    auto const world = robotik::parseWorld(
        "entities: [{ id: cube, type: body, shap: { type: box } }]");
    ASSERT_FALSE(world);
    EXPECT_NE(world.error().find("cube"), std::string::npos) << world.error();
    EXPECT_NE(world.error().find("shap"), std::string::npos) << world.error();
    EXPECT_FALSE(robotik::parseWorld("entities: ["));
}

// ----------------------------------------------------------------------------
TEST(StandaloneCell, ABrokenWorldIsAMessage)
{
    auto const opened = robotik::StandaloneCell::open(robotik::CellDesc{});
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("robot"), std::string::npos);
}

//! A driver without hardware: the joints reach their targets at once.
class InstantDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo&) override
    {
        ++attached;
    }
    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}
    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
    // -----------------------------------------------------------------------------
    void read(robotik::RobotIo& p_robot) noexcept override
    {
        for (robotik::JointId id = 0; id < p_robot.countJoints(); ++id)
        {
            if (!p_robot.isPrismatic(id))
            {
                p_robot.measureJoint(robotik::Revolute{ id },
                                     robotik::Radians(p_robot.getTarget(id)),
                                     robotik::AngularVelocity(0.0));
            }
        }
    }
    int attached = 0;
};

// ----------------------------------------------------------------------------
TEST(StandaloneRobot, BuildsTheBackendItIsGiven)
{
    InstantDriver* driver = nullptr;
    robotik::StandaloneRobot arm =
        robotik::require(robotik::StandaloneRobot::open(
            "robotik.robots.generic.arm6.robot_6axis",
            { .backend =
                  [&driver](std::filesystem::path const&,
                            robotik::ToolMount const&)
              {
                  auto made = std::make_unique<InstantDriver>();
                  driver = made.get();
                  return made;
              } }));
    ASSERT_NE(driver, nullptr);
    EXPECT_EQ(driver->attached, 1);
    EXPECT_EQ(arm.runtime().getPhysics(), nullptr); // not MuJoCo
    robotik::JointSet& joints = arm.robot().getJoints();
    robotik::Revolute const joint = joints.requireRevolute("joint2");
    joints.moveTo(joint, 0.4_rad);
    arm.step(0.01_s);
    EXPECT_NEAR(joints.getPosition(joint).value(), 0.4, 1e-9);
}
