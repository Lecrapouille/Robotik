// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A description written in C++ follows the rules of a world file: a broken
// rule is a message, never an abort.

#include "main.hpp"

#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <stdexcept>

// -----------------------------------------------------------------------------
//! A description with the 6-axis arm alone.
static robotik::CellDesc oneArm()
{
    robotik::EntityDesc arm;
    arm.id = "arm";
    arm.type = robotik::EntityDesc::Type::Robot;
    arm.model =
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf");
    robotik::CellDesc description;
    description.entities = { arm };
    return description;
}

// -----------------------------------------------------------------------------
TEST(ValidateDescription, AnEmptyDescriptionIsAMessage)
{
    auto const opened = robotik::Simulation::openWorld(robotik::CellDesc{});
    ASSERT_FALSE(opened) << "an empty world must not reach the first robot";
    EXPECT_EQ(opened.error(),
              "world: a robot, or a device of the cell (cell:), is required");

    compages::world::World world;
    EXPECT_THROW(robotik::SimulatedCell(world, robotik::CellDesc{}),
                 std::runtime_error);
}

// -----------------------------------------------------------------------------
//! Counts the calls of a scenario logic and ends the run after 0.1 s.
class CountingLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void act(robotik::RobotContext& p_context,
             robotik::Seconds /*p_dt*/) override
    {
        ++acts;
        robot = p_context.robot.id();
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override
    {
        return p_context.time >= robotik::Seconds(0.1)
                   ? robotik::Status::SUCCESS
                   : robotik::Status::RUNNING;
    }

    int acts = 0;
    std::string robot;
};

// -----------------------------------------------------------------------------
TEST(ValidateDescription, ACellOfDevicesNeedsNoRobot)
{
    // A station of sensors: one camera fixed to the cell, no robot.
    robotik::CellDesc description;
    robotik::SensorDesc camera;
    camera.name = "webcam";
    camera.type = robotik::SensorDesc::Type::Camera;
    description.sensors.push_back(camera);
    CountingLogic logic;
    // Not a test of the camera: it draws no picture.
    robotik::MissionSpec spec;
    spec.perception.fidelity = robotik::PerceptionFidelity::Truth;
    robotik::Scenario scenario;
    scenario.cell = description;
    scenario.mission = spec;
    auto opened = robotik::Simulation::open(std::move(scenario), &logic);
    ASSERT_TRUE(opened) << opened.error();
    robotik::Simulation& simulation = *opened.value();
    EXPECT_TRUE(simulation.cell().runtimes().empty());
    EXPECT_TRUE(simulation.mission().cellContext().robots.empty());
    EXPECT_NE(
        simulation.cell().devices().sensors().find<robotik::Camera>("webcam"),
        nullptr);
    EXPECT_THROW((void)simulation.cell().robot(), std::logic_error);

    // The clock goes on; the logic acts once a step, with the devices.
    for (int i = 0;
         i < 20 && simulation.mission().status() != robotik::Status::SUCCESS;
         ++i)
    {
        opened.value()->step(robotik::Seconds(0.01));
    }
    EXPECT_NEAR(simulation.cell().time().value(), 0.1, 1e-9);
    EXPECT_EQ(logic.acts, 10);
    EXPECT_EQ(logic.robot, "cell");
    EXPECT_EQ(simulation.mission().status(), robotik::Status::SUCCESS);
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
    auto const opened = robotik::Simulation::openWorld(hanging);
    ASSERT_FALSE(opened);
    EXPECT_EQ(opened.error(),
              "world, entity 'cube': attach.parent 'table' "
              "is not another entity");

    EXPECT_TRUE(robotik::validate(oneArm()));
}
