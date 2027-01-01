// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 08-DropCube.cpp
//! Describe a world in C++, then the same world in YAML.
//!
//! The first lessons used a robot alone. Here a cell contains the robot and the
//! objects around it. They share the same physics and the same clock.
//!
//! A world is data: a list of robots and objects. You can fill the structures
//! in C++, or write a text in YAML. The two give the same structure, CellDesc.
//! The next lessons use YAML: it is shorter, and you can change it without a
//! new compilation.
// ****************************************************************************

#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! The world in C++: an arm, a floor, and a cube 1 m above the floor.
static robotik::CellDesc worldInCpp()
{
    robotik::CellDesc world;
    world.id = "world";
    world.floor = true;
    // Rigid: the objects fall and touch each other.
    world.physics.fidelity = robotik::PhysicsFidelity::Rigid;

    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    // The name of a model in the packs of data/packs, then its file.
    arm.model = robotik::require(robotik::AssetResolver::standard().resolveModel(
        "robotik.robots.generic.arm6.robot_6axis"));
    arm.home.set("joint2", 0.3_rad);
    world.entities.push_back(arm);

    robotik::EntityDesc cube;
    cube.id = "cube";
    cube.type = robotik::EntityDesc::Type::Body;
    cube.physics = robotik::EntityDesc::Physics::Free;
    cube.mass = robotik::Mass(0.1);
    cube.shape = robotik::ShapeDesc{};
    cube.shape->size = robotik::Vector3(0.05, 0.05, 0.05);
    cube.pose.position = robotik::Vector3(1.0, 0.0, 1.0);
    world.entities.push_back(cube);
    return world;
}

//! The same world in YAML. Compare it line by line with the function above. The
//! units are metres, radians and kilograms: a text has no type for a unit.
static constexpr char const* WORLD_IN_YAML = R"(
physics: { fidelity: rigid }
floor: true
entities:
  - id: arm
    type: robot
    model: robotik.robots.generic.arm6.robot_6axis
    home: { joint2: 0.3 }
  - id: cube
    type: body
    physics: free
    mass: 0.1
    shape: { type: box, size: [0.05, 0.05, 0.05] }
    pose: { position: [1.0, 0.0, 1.0] }
)";

// -----------------------------------------------------------------------------
//! Lets the cube fall while the arm moves.
//! @return True when the cube is on the floor and the arm at its target.
static bool drop(char const* p_name, robotik::CellDesc p_world)
{
    // Step 1: build the cell. This can fail (an unknown joint, a model without
    // file): `require` then throws.
    std::unique_ptr<robotik::SimulatedCell> cell =
        robotik::require(robotik::SimulatedCell::open(std::move(p_world)));

    // Step 2: command the arm as in lesson 1. The cell has one robot, so
    // `robot()` needs no name. The target is not the angle at the start: a
    // test that passes without a movement proves nothing.
    robotik::JointSet& joints = cell->robot().joints();
    robotik::Revolute const shoulder = joints.requireRevolute("joint2");
    double const start = joints.position(shoulder).value();
    joints.moveTo(shoulder, 0.6_rad);

    // Step 3: let 3 s pass. The arm moves while the cube falls.
    cell->run(3.0_s);

    // Step 4: check. `requirePose` reads the true position of the cube in the
    // simulator. A real robot does not know it: it needs a camera. Use the
    // truth in a test only, never to decide what the robot does.
    double const height = cell->requirePose("cube").position.z;
    double const angle = joints.position(shoulder).value();
    std::cout << p_name << ": joint2 from " << start << " to " << angle
              << " rad, cube centre " << height << " m\n";

    // The centre of a cube of 5 cm on the floor is at 2.5 cm.
    bool const onFloor = height >= 0.0 && height < 0.1;
    return onFloor && std::abs(start - 0.3) <= 0.01 &&
           std::abs(angle - 0.6) <= 0.02;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        bool const cpp = drop("C++ ", worldInCpp());
        // `parseWorld` reads the text. `loadWorld` reads a file.
        bool const yaml =
            drop("YAML", robotik::require(robotik::parseWorld(WORLD_IN_YAML)));
        return cpp && yaml ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
