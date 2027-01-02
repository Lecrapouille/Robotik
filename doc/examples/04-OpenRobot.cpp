// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 04-OpenRobot.cpp
//! The ways to open a robot, and how to choose.
//!
//! | You want | Call | You get |
//! |----------|------|---------|
//! | The arm that you know, with its physics | @c simulate<View>() | the scene and the arm by its names |
//! | To calculate only | @c simulate<View>({ .physics = std::nullopt }) | the same, and nothing moves |
//! | A robot chosen when the program runs | @c RobotScene::open(model) | the scene; find the joints by their names |
//! | Skills, a mission | @c Simulation::openRobot(name) | a simulation: a cell and a mission |
//! | Objects around the robot | @c Simulation::openWorld(world) | the same, with the world: lesson 9 |
//! | A real robot | @c robots::arm6::create(cell, driver) | the arm by its names, without simulator: lesson 24 |
//!
//! The first five are simulations. A program for a real robot has no scene and
//! calls `create`. Its commands are the same: arm.shoulder().moveTo(0.3_rad).
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The robot is known at the build, and the motors are simulated.
static bool openWithPhysics()
{
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());
    arm.shoulder().moveTo(0.3_rad);
    robotik::require(scene->run(4.0_s));
    std::cout << "With physics: " << arm.shoulder().position() << '\n';
    return robotik::isNear(arm.shoulder().position(), 0.3_rad, 0.02_rad);
}

// -----------------------------------------------------------------------------
//! The same robot without motors: a command has no effect. Use it to calculate
//! where the tool would be. It is quicker to open.
static bool openToCalculate()
{
    auto const [scene, arm] = robotik::require(
        robotik::simulate<robots::arm6::View>({ .physics = std::nullopt }));
    arm.shoulder().moveTo(0.3_rad);
    robotik::require(scene->run(4.0_s));
    std::cout << "Without physics: " << arm.shoulder().position() << '\n';
    return robotik::isNear(arm.shoulder().position(), 0.0_rad, 1e-9_rad);
}

// -----------------------------------------------------------------------------
//! The name of the model is a text: a person could type it.
//! @param p_model Name in an asset pack, or the path of a URDF file.
static bool openByName(std::string const& p_model)
{
    std::unique_ptr<robotik::RobotScene> const scene =
        robotik::require(robotik::RobotScene::open(p_model));
    robotik::Axis<robotik::Radians> const shoulder = robotik::require(
        robotik::axis<robotik::Radians>(scene->robot().joints(), "joint2"));
    shoulder.moveTo(0.3_rad);
    robotik::require(scene->run(4.0_s));
    std::cout << "By name: " << shoulder.position() << '\n';
    return robotik::isNear(shoulder.position(), 0.3_rad, 0.02_rad);
}

// -----------------------------------------------------------------------------
//! A simulation has a cell (the robot and its physics) and a mission (its skills).
//! The robot is already open: `view` gives its names, and opens nothing.
static bool openForAMission()
{
    std::unique_ptr<robotik::Simulation> const simulation =
        robotik::require(robotik::Simulation::openRobot(
            "robotik.robots.generic.arm6.arm_6axis"));
    robots::arm6::View const arm =
        robotik::require(robots::arm6::view(simulation->cell().robot()));
    std::cout << "For a mission: robot '" << arm.robot().id() << "', "
              << arm.robot().joints().countJoints() << " joints\n";
    return &arm.robot() == &simulation->cell().robot();
}

// -----------------------------------------------------------------------------
static int example()
{
    bool right = openWithPhysics();
    right = openToCalculate() && right;
    right = openByName("robotik.robots.generic.arm6.robot_6axis") && right;
    right = openForAMission() && right;
    return right ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
