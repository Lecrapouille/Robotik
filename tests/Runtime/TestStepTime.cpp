// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A step moves the clock forward, and the physics covers the same time.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <limits>
#include <stdexcept>

// -----------------------------------------------------------------------------
//! The 6-axis arm and a free cube 1 m above the floor, rigid physics.
static robotik::CellDesc fallingCube()
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    robotik::EntityDesc cube;
    cube.id = "cube";
    cube.type = robotik::EntityDesc::Type::Body;
    cube.shape = robotik::ShapeDesc{};
    cube.physics = robotik::EntityDesc::Physics::Free;
    cube.pose.position = { 1.0, 0.0, 1.0 };
    robotik::CellDesc description;
    description.floor = true;
    description.entities = { arm, cube };
    description.physics.fidelity = robotik::PhysicsFidelity::Rigid;
    return description;
}

// -----------------------------------------------------------------------------
TEST(StepTime, AStepThatDoesNotMoveTheClockIsRefused)
{
    auto opened = robotik::Simulation::openWorld(fallingCube());
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();
    double const nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(simulation.step(robotik::Seconds(0.0)), std::invalid_argument);
    EXPECT_THROW(simulation.step(robotik::Seconds(-0.01)),
                 std::invalid_argument);
    EXPECT_THROW(simulation.step(robotik::Seconds(nan)), std::invalid_argument);
    EXPECT_THROW((void)robotik::run(
                     simulation, robotik::Seconds(1.0), robotik::Seconds(0.0)),
                 std::invalid_argument);
    EXPECT_THROW((void)robotik::run(simulation, robotik::Seconds(-1.0)),
                 std::invalid_argument);
    EXPECT_EQ(simulation.cell().time(), robotik::Seconds(0.0));
}

// -----------------------------------------------------------------------------
TEST(StepTime, OnlyTheSimulationRestartsTheWorld)
{
    auto simulation =
        robotik::require(robotik::Simulation::openWorld(fallingCube()));
    auto& mission = simulation->mission();
    ASSERT_EQ(&mission.cell(), &simulation->cell());
    simulation->step(robotik::Seconds(0.01));
    EXPECT_DOUBLE_EQ(simulation->time().value(), 0.01);
    mission.reset();
    EXPECT_DOUBLE_EQ(simulation->time().value(), 0.01);
    simulation->reset();
    EXPECT_DOUBLE_EQ(simulation->time().value(), 0.0);
    EXPECT_FALSE(simulation->finished());
}

// -----------------------------------------------------------------------------
TEST(StepTime, ThePhysicsCoversTheTimeOfTheStep)
{
    // The requested 0.0025 s is not a multiple of the normal MuJoCo step, 0.002
    // s. Previously each call made only one physics step. The cube then fell
    // for 0.08 s while the clock reported 0.1 s.
    double heights[2] = {};
    double const steps[2] = { 0.01, 0.0025 };
    for (int i = 0; i < 2; ++i)
    {
        auto opened = robotik::Simulation::openWorld(fallingCube());
        ASSERT_TRUE(opened) << opened.error();
        robotik::SimulatedCell& cell = opened.value()->cell();
        while (cell.time().value() < 0.1 - 1e-9)
        {
            cell.step(robotik::Seconds(steps[i]));
        }
        EXPECT_NEAR(cell.time().value(), 0.1, 1e-9);
        heights[i] = cell.requirePose("cube").position.z;
    }
    EXPECT_LT(heights[0], 1.0 - 0.04) << "the cube falls about 5 cm in 0.1 s";
    EXPECT_NEAR(heights[0], heights[1], 1e-3);
}
