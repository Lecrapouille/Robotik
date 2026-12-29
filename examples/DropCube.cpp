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

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Cell/StandaloneCell.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Place the cube away from the arm so gravity alone brings it to the floor.
static robotik::CellDesc armAndCube()
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = robotik::require(robotik::AssetResolver::standard().resolveModel(
        "robotik.robots.generic.arm6.robot_6axis"));

    robotik::EntityDesc cube;
    cube.id = "cube";
    cube.type = robotik::EntityDesc::Type::Body;
    cube.shape = robotik::ShapeDesc{};
    cube.physics = robotik::EntityDesc::Physics::Free;
    cube.pose.position = { 1.0, 0.0, 1.0 };

    robotik::CellDesc world;
    world.floor = true;
    world.physics.fidelity = robotik::PhysicsFidelity::Rigid;
    world.entities = { arm, cube };
    return world;
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        auto world = robotik::require(robotik::StandaloneCell::open(armAndCube()));
        auto& cell = world.cell();
        auto& joints = cell.robot().getJoints();
        auto const joint = joints.requireRevolute("joint2");
        joints.moveTo(joint, 0.3_rad);

        // A single clock advances the arm and the falling cube together.
        for (int tick = 0; tick < 300; ++tick)
        {
            world.step(0.01_s);
        }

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
