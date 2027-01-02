// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Compages/World/World.hpp"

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
TEST(OpenSimulatedCell, RobotsAndObjectsMoveWithoutAJob)
{
    auto opened = robotik::require(robotik::SimulatedCell::open(armAndCube()));
    robotik::SimulatedCell& cell = *opened;
    robotik::JointSet& joints = cell.robot().joints();
    robotik::Revolute const joint = joints.requireRevolute("joint2");
    robotik::Axis(joints, joint).moveTo(0.3_rad);
    opened->run(3.0_s);
    // The physics moved the arm and dropped the cube; no skill ran.
    EXPECT_NEAR(joints.position(joint).value(), 0.3, 0.02);
    EXPECT_NEAR(
        cell.requirePose("cube").position.z, 0.02, 0.005); // on the floor
    EXPECT_NEAR(cell.time().value(), 3.0, 1e-6);
}

// ----------------------------------------------------------------------------
TEST(OpenSimulatedCell, AWorldTextNamesItsMistake)
{
    auto const world = robotik::parseWorld(
        "entities: [{ id: cube, type: body, shap: { type: box } }]");
    ASSERT_FALSE(world);
    EXPECT_NE(world.error().find("cube"), std::string::npos) << world.error();
    EXPECT_NE(world.error().find("shap"), std::string::npos) << world.error();
    EXPECT_FALSE(robotik::parseWorld("entities: ["));
}

// ----------------------------------------------------------------------------
TEST(OpenSimulatedCell, ABrokenWorldIsAMessage)
{
    auto const opened = robotik::SimulatedCell::open(robotik::CellDesc{});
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
                p_robot.measureJoint(id, p_robot.target(id), 0.0);
            }
        }
    }
    // -----------------------------------------------------------------------------
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return true;
    }
    int attached = 0;
};

// ----------------------------------------------------------------------------
TEST(OpenRobotScene, BuildsTheBackendItIsGiven)
{
    InstantDriver* driver = nullptr;
    auto arm = robotik::require(robotik::RobotScene::open(
        "robotik.robots.generic.arm6.robot_6axis",
        { .backend =
              [&driver](std::filesystem::path const&, robotik::ToolMount const&)
          {
              auto made = std::make_unique<InstantDriver>();
              driver = made.get();
              return made;
          } }));
    ASSERT_NE(driver, nullptr);
    EXPECT_EQ(driver->attached, 1);
    EXPECT_EQ(arm->runtime().physics(), nullptr); // not MuJoCo
    robotik::JointSet& joints = arm->robot().joints();
    robotik::Revolute const joint = joints.requireRevolute("joint2");
    robotik::Axis(joints, joint).moveTo(0.4_rad);
    arm->step(0.01_s);
    EXPECT_NEAR(joints.position(joint).value(), 0.4, 1e-9);
}

// ----------------------------------------------------------------------------
TEST(OpenSimulatedCell, StepsWithTheContractOfEveryCell)
{
    using Status = robotik::RobotRuntime::StepStatus;
    auto opened = robotik::require(robotik::SimulatedCell::open(armAndCube()));
    robotik::RoboticCell& cell = *opened;
    EXPECT_EQ(cell.step(0.0_s), Status::INVALID_PERIOD);
    EXPECT_EQ(cell.step(0.01_s), Status::OK);

    // Stopped, nothing moves: not the clock, not the cube that falls.
    cell.deactivate();
    double const height = opened->requirePose("cube").position.z;
    EXPECT_EQ(cell.step(0.01_s), Status::NOT_ACTIVE);
    EXPECT_NEAR(cell.time().value(), 0.01, 1e-12);
    EXPECT_EQ(opened->requirePose("cube").position.z, height);
    robotik::require(cell.activate());
    EXPECT_EQ(cell.step(0.01_s), Status::OK);
    EXPECT_LT(opened->requirePose("cube").position.z, height);
}

// ----------------------------------------------------------------------------
TEST(OpenSimulatedCell, OneRobotWithItsBackendAsksForTheOthers)
{
    // Without this, the second robot stayed still for the whole run.
    compages::world::World world;
    robotik::SimulatedCell cell(world, robotik::require(robotik::parseWorld(R"(
        entities:
          - { id: left, use: robotik.robots.generic.arm6.arm_6axis }
          - id: right
            use: robotik.robots.generic.arm6.arm_6axis
            pose: { position: [1.0, 0.0, 0.0] }
    )")));
    cell.requireRuntime("left").connect(std::make_unique<InstantDriver>());
    auto const started = cell.activate();
    ASSERT_FALSE(started);
    EXPECT_NE(started.error().find("'right' has no backend"), std::string::npos)
        << started.error();
}
