// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A description written in C++ follows the rules of a world file: a broken
// rule is a message, never an abort.

#include "main.hpp"

#include "RobotIK/Mission/StandaloneMission.hpp"

#include <stdexcept>

// -----------------------------------------------------------------------------
//! A description with the 6-axis arm alone.
static robotik::CellDesc oneArm()
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model = repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    robotik::CellDesc description;
    description.entities = { arm };
    return description;
}

// -----------------------------------------------------------------------------
TEST(ValidateDescription, AnEmptyDescriptionIsAMessage)
{
    auto const opened =
        robotik::StandaloneMission::open(robotik::CellDesc{});
    ASSERT_FALSE(opened) << "an empty world must not reach the first robot";
    EXPECT_EQ(opened.error(), "world: an entity of type robot is required");

    compages::world::World world;
    EXPECT_THROW(robotik::RoboticCell(world, robotik::CellDesc{}),
                 std::runtime_error);
}

// -----------------------------------------------------------------------------
TEST(ValidateDescription, TheRulesOfTheWorldFileHoldInCpp)
{
    robotik::CellDesc twice = oneArm();
    twice.entities.push_back(twice.entities.front());
    robotik::Result<void> const repeated = robotik::validate(twice);
    ASSERT_FALSE(repeated);
    EXPECT_EQ(repeated.error(), "world: entity 'arm' is declared twice");

    robotik::CellDesc prop = oneArm();
    robotik::EntityDesc box;
    box.id = "box";
    box.type = robotik::EntityDesc::Type::Prop;
    box.shape = robotik::ShapeDesc{};
    box.physics = robotik::EntityDesc::Physics::Free;
    prop.entities.push_back(box);
    robotik::Result<void> const physics = robotik::validate(prop);
    ASSERT_FALSE(physics);
    EXPECT_EQ(physics.error(),
              "world, entity 'box': a prop is a shape without physics");

    robotik::CellDesc hanging = oneArm();
    robotik::EntityDesc cube;
    cube.id = "cube";
    cube.type = robotik::EntityDesc::Type::Body;
    cube.shape = robotik::ShapeDesc{};
    cube.physics = robotik::EntityDesc::Physics::Free;
    cube.attach = robotik::Attachment{ .parent = "table" };
    hanging.entities.push_back(cube);
    auto const opened = robotik::StandaloneMission::open(hanging);
    ASSERT_FALSE(opened);
    EXPECT_EQ(opened.error(),
              "world, entity 'cube': attach.parent 'table' "
              "is not another entity");

    EXPECT_TRUE(robotik::validate(oneArm()));
}
