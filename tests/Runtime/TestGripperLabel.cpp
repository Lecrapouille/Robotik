// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "simulation/Cell/Grasp/GraspModel.hpp"

#include "Compages/World/World.hpp"

#include "runtime/Robot/RuntimeInternals.hpp"

// -----------------------------------------------------------------------------
//! A 6-axis arm without physics, with a vacuum cup on its tool frame.
static std::unique_ptr<robotik::RobotScene> armWithCup()
{
    return robotik::require(robotik::RobotScene::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf")
            .string(),
        { .physics = std::nullopt,
          .devices = [](robotik::RobotRuntime& p_robot)
          { p_robot.addActuator<robotik::VacuumGripper>("vacuum"); } }));
}

// ----------------------------------------------------------------------------
TEST(GripperLabel, TheVacuumIsMeasuredTheEntityStaysInTheCell)
{
    auto robot = armWithCup();
    auto& cup =
        robot->robot().requireActuator<robotik::VacuumGripper>("vacuum");
    compages::world::EntityId const cube = robot->world().entity("cube").id();
    robotik::HeldObjects held;

    held.hold(robot->runtime(), cup, cube);
    EXPECT_TRUE(cup.isHolding());
    EXPECT_EQ(held.of(cup), cube);

    held.drop(robot->runtime(), cup);
    EXPECT_FALSE(cup.isHolding());
    EXPECT_FALSE(held.of(cup).valid());

    // An invalid id holds nothing.
    held.hold(robot->runtime(), cup, compages::world::EntityId{});
    EXPECT_FALSE(cup.isHolding());
}

// ----------------------------------------------------------------------------
TEST(GripperLabel, LosingTheVacuumForgetsTheLabel)
{
    auto robot = armWithCup();
    auto& cup =
        robot->robot().requireActuator<robotik::VacuumGripper>("vacuum");
    robotik::RuntimeInternals::measureHolding(robot->runtime(), cup, true);
    cup.setLabel("red_cube");
    EXPECT_EQ(cup.label(), "red_cube");

    // Still held: the label stays.
    robotik::RuntimeInternals::measureHolding(robot->runtime(), cup, true);
    EXPECT_EQ(cup.label(), "red_cube");

    robotik::RuntimeInternals::measureHolding(robot->runtime(), cup, false);
    EXPECT_TRUE(cup.label().empty());
}
