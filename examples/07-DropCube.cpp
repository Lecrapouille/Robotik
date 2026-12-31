// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 07-DropCube.cpp
//! Step one physics world containing an arm and a free cube.
//!
//! The first lessons used a robot alone. Here a cell contains the robot and the
//! objects around it. They share the same physics and the same clock.
// ****************************************************************************

#include "RobotIK/Simulation/Cell/SimulatedCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <cmath>
#include <exception>
#include <iostream>
#include <memory>

using namespace robotik::literals;

//! The world, written in YAML in the program. It can also be in a file.
//! The arm, and a cube that starts away from it: gravity alone moves the cube.
//! The words are those of a world file (doc/reference/02-world-file.md), and the
//! physics: of a scenario.
static constexpr char const* ARM_AND_CUBE = R"(
physics: { fidelity: rigid }
floor: true
entities:
  - { id: arm, use: robotik.robots.generic.arm6.arm_6axis }
  - id: cube
    type: body
    physics: free
    mass: 0.1
    shape: { type: box, size: [0.05, 0.05, 0.05] }
    pose: { position: [1.0, 0.0, 1.0] }
)";

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: read the text of the world, then build the cell. Each call can
        // fail (a wrong word, an unknown robot): `require` then throws.
        std::unique_ptr<robotik::SimulatedCell> cell =
            robotik::require(robotik::SimulatedCell::open(
                robotik::require(robotik::parseWorld(ARM_AND_CUBE))));

        // Step 2: command the arm as in lesson 1. The cell has one robot, so
        // `robot()` needs no name.
        robotik::JointSet& joints = cell->robot().joints();
        robotik::Revolute const joint = joints.requireRevolute("joint2");
        joints.moveTo(joint, 0.3_rad);

        // Step 3: let 3 s pass. The arm moves while the cube falls.
        cell->run(3.0_s);

        // Step 4: check. `requirePose` reads the true position of the cube in the
        // simulator. A real robot does not know it: it needs a camera. Use the
        // truth in a test only, never to decide what the robot does.
        double const height = cell->requirePose("cube").position.z;
        double const angle = joints.position(joint).value();
        std::cout << "joint2 " << angle << " rad, cube centre " << height << " m\n";

        // The centre of a cube of 5 cm on the floor is at 2.5 cm.
        bool const onFloor = height >= 0.0 && height < 0.1;
        return onFloor && std::abs(angle - 0.3) <= 0.02 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
