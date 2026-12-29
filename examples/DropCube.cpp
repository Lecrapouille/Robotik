// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DropCube.cpp
//! Step one physics world containing an arm and a free cube.
// ****************************************************************************

#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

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
        auto world = robotik::require(robotik::StandaloneCell::open(
            robotik::require(robotik::parseWorld(ARM_AND_CUBE))));
        auto& cell = world.cell();
        auto& joints = cell.robot().getJoints();
        auto const joint = joints.requireRevolute("joint2");
        joints.moveTo(joint, 0.3_rad);

        // A single clock advances the arm and the falling cube together.
        world.run(3.0_s);

        // Read the simulator here to check the outcome of the experiment.
        double const height = cell.requirePose("cube").position.z;
        double const angle = joints.getPosition(joint).value();
        std::cout << "joint2 " << angle << " rad, cube centre " << height << " m\n";
        bool const onFloor = height >= 0.0 && height < 0.1;
        return onFloor && std::abs(angle - 0.3) <= 0.02 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
