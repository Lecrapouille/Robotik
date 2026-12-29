// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The level of locomotion of a scenario (physics.locomotion): read at load,
// refused when it cannot be honoured, and applied by the cell.

#include "main.hpp"

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"
#include "RobotIK/Simulation/Cell/RoboticCell.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

using namespace robotik::literals;

namespace
{
//! A Mecanum base alone on the floor.
char const* const BASE = R"(
world:
  id: floor
  entities:
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
)";

// -----------------------------------------------------------------------------
//! The scenario of @p p_world with the physics section @p p_physics (empty:
//! none).
robotik::Result<robotik::Scenario> load(char const* p_world,
                                        std::string const& p_physics)
{
    std::string text = "scenario:\n  id: roll\n";
    if (!p_physics.empty())
    {
        text += "  physics: " + p_physics + "\n";
    }
    robotik::ScenarioSource source;
    source.scenario = robotik::ConfigNode::parse(text).take();
    source.world = robotik::ConfigNode::parse(p_world).take();
    source.package = ".";
    return robotik::readScenario(source, testAssets());
}

// -----------------------------------------------------------------------------
//! The load error of @p p_world with @p p_physics, or empty.
std::string errorOf(char const* p_world, std::string const& p_physics)
{
    auto const scenario = load(p_world, p_physics);
    return scenario ? std::string() : scenario.error();
}

//! What a dynamic base did after a drive.
struct Drive
{
    robotik::Pose start;    //!< True base before the drive.
    robotik::Pose end;      //!< True base after the drive.
    robotik::Pose late;     //!< True base 0.5 s before the end.
    double wheels = 0.0;    //!< Forward speed the wheels measured at the end.
    double forward = 0.0;   //!< True forward speed at the end.
    std::size_t joints = 0; //!< Joints the robot sees.
};

// -----------------------------------------------------------------------------
//! Drives the Mecanum base of @p p_world with dynamic locomotion at
//! @p p_velocity for @p p_time, and says where it went.
Drive driveDynamic(std::string const& p_world,
                   robotik::PlanarVelocity const& p_velocity,
                   double p_time)
{
    compages::world::World world;
    robotik::Simulation simulation(
        world,
        robotik::require(load(p_world.c_str(), "{ locomotion: dynamic }")));
    robotik::RobotRuntime& runtime = simulation.cell().requireRuntime("base");
    auto& base = runtime.robot().requireActuator<robotik::MobileBase>("drive");
    Drive drive;
    drive.start = runtime.getTrueBase().pose;
    drive.joints = runtime.robot().getJoints().countJoints();
    int const steps = static_cast<int>(p_time / 0.01);
    for (int step = 0; step < steps; ++step)
    {
        if (step == steps - 50)
        {
            drive.late = runtime.getTrueBase().pose;
        }
        (void)base.drive(p_velocity);
        simulation.step(0.01_s);
    }
    drive.end = runtime.getTrueBase().pose;
    drive.wheels = base.getVelocity().forward.value();
    drive.forward = runtime.getTrueBase().twist.linear.x.value();
    return drive;
}
} // namespace

// -----------------------------------------------------------------------------
//! The level is read, the default is kinematic, and an unknown level is a
//! load error, never a silent fall back.
TEST(Locomotion, ReadsTheLevelAndRefusesAnUnknownOne)
{
    auto const none = robotik::require(load(BASE, ""));
    EXPECT_FALSE(none.cell.physics.locomotion);
    EXPECT_EQ(robotik::locomotionOf(none.cell.physics),
              robotik::LocomotionFidelity::Kinematic);

    auto const ideal = robotik::require(load(BASE, "{ locomotion: ideal }"));
    EXPECT_EQ(robotik::locomotionOf(ideal.cell.physics),
              robotik::LocomotionFidelity::Ideal);

    auto const dynamic =
        robotik::require(load(BASE, "{ locomotion: dynamic }"));
    EXPECT_EQ(robotik::locomotionOf(dynamic.cell.physics),
              robotik::LocomotionFidelity::Dynamic);
    EXPECT_THAT(errorOf(BASE, "{ locomotion: fast }"),
                HasSubstr("ideal, kinematic or dynamic"));
}

// -----------------------------------------------------------------------------
//! A level of locomotion needs a mobile base, and a base that moves outside
//! the physics cannot share the world with physical bodies.
TEST(Locomotion, RefusesAWorldItCannotMove)
{
    char const* const arm = R"(
world:
  id: desk
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
)";
    EXPECT_THAT(errorOf(arm, "{ locomotion: ideal }"),
                HasSubstr("needs a robot with a mobile base"));

    char const* const wall = R"(
world:
  id: floor
  entities:
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
    - { id: wall, type: body, model: robotik.tools.vacuum, physics: fixed,
        pose: { position: [1.0, 0.0, 0.0] } }
)";
    EXPECT_THAT(errorOf(wall, ""), HasSubstr("moves outside the physics"));
}

// -----------------------------------------------------------------------------
//! The cell moves the base with the declared level: at ideal the wheels
//! turn at their command after one step, at kinematic they lag.
TEST(Locomotion, CellMovesTheBaseAtTheDeclaredLevel)
{
    for (char const* const level : { "ideal", "kinematic" })
    {
        compages::world::World world;
        robotik::Simulation simulation(
            world,
            robotik::require(
                load(BASE, std::string("{ locomotion: ") + level + " }")));
        robotik::RobotRuntime& runtime =
            simulation.cell().requireRuntime("base");
        ASSERT_NE(dynamic_cast<robotik::KinematicBase*>(runtime.getBackend()),
                  nullptr)
            << level;
        auto& base =
            runtime.robot().requireActuator<robotik::MobileBase>("drive");
        (void)base.drive({ 0.0_mps, 0.3_mps, 0.0_rad_per_s });
        simulation.step(0.01_s);
        double const lateral = base.getVelocity().lateral.value();
        if (std::string(level) == "ideal")
        {
            EXPECT_NEAR(lateral, 0.3, 1e-9);
        }
        else
        {
            EXPECT_NEAR(lateral, 0.3 * (1.0 - std::exp(-0.2)), 1e-9);
        }
    }
}

// -----------------------------------------------------------------------------
//! Another robot beside a base that moves outside the physics needs a
//! backend from its scenario logic: without one, the start says why.
TEST(Locomotion, RobotBesideAKinematicBaseNeedsABackend)
{
    char const* const both = R"(
world:
  id: floor
  entities:
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
    - id: arm
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      pose: { position: [2, 0, 0] }
)";
    auto const scenario = robotik::require(load(both, ""));
    compages::world::World world;
    try
    {
        robotik::Simulation simulation(world, scenario);
        FAIL() << "a robot without backend was accepted";
    }
    catch (std::runtime_error const& p_error)
    {
        EXPECT_THAT(p_error.what(), HasSubstr("robot 'arm' has no backend"));
    }
}

// -----------------------------------------------------------------------------
//! Dynamic: MuJoCo moves the base on rollers it adds to the wheels. The base
//! goes where the wheels push it, keeps its height, and the robot still sees
//! its four wheel joints only.
TEST(Locomotion, DynamicBaseRollsOnItsRollers)
{
    Drive const side =
        driveDynamic(BASE, { 0.0_mps, 0.3_mps, 0.0_rad_per_s }, 3.0);
    EXPECT_EQ(side.joints, 4U);
    double const lateral = side.end.position.y - side.start.position.y;
    EXPECT_GT(lateral, 0.75);
    EXPECT_LT(lateral, 0.9);
    EXPECT_NEAR(side.end.position.x, side.start.position.x, 0.02);
    EXPECT_NEAR(side.end.position.z, side.start.position.z, 0.01);

    Drive const turn =
        driveDynamic(BASE, { 0.0_mps, 0.0_mps, 0.8_rad_per_s }, 2.0);
    double const yaw =
        2.0 * std::atan2(turn.end.rotation.z, turn.end.rotation.w);
    EXPECT_GT(yaw, 1.3);
    EXPECT_LT(yaw, 1.6);
    EXPECT_NEAR(turn.end.position.x, turn.start.position.x, 0.02);
    EXPECT_NEAR(turn.end.position.y, turn.start.position.y, 0.02);
}

// -----------------------------------------------------------------------------
//! On ice the wheels turn at their command but the base lags far behind:
//! the wheels tell a speed the base does not have.
TEST(Locomotion, DynamicBaseSlipsOnASlipperyFloor)
{
    std::string const ice = std::string(BASE) + "  floor: { friction: 0.02 }\n";
    Drive const drive =
        driveDynamic(ice, { 0.5_mps, 0.0_mps, 0.0_rad_per_s }, 1.0);
    EXPECT_GT(drive.wheels, 0.4);
    EXPECT_LT(drive.forward, 0.5 * drive.wheels);
}

// -----------------------------------------------------------------------------
//! A base on a stand, its wheels in the air: the wheels turn, it stays.
TEST(Locomotion, DynamicBaseLiftedDoesNotMove)
{
    std::string const stand = R"(
world:
  id: stand
  entities:
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.15] }
    - { id: stand, type: body, physics: free, mass: 500,
        shape: { type: box, size: [0.3, 0.2, 0.1] },
        pose: { position: [0, 0, 0.05] } }
)";
    Drive const drive =
        driveDynamic(stand, { 0.3_mps, 0.0_mps, 0.0_rad_per_s }, 2.0);
    EXPECT_GT(drive.wheels, 0.25);
    EXPECT_NEAR(drive.end.position.x, drive.start.position.x, 0.01);
}

// -----------------------------------------------------------------------------
//! A wall (a free box of 2 t: the base cannot push it) stops the base: its chassis touches the wall and stays there.
TEST(Locomotion, DynamicBaseStopsAtAWall)
{
    std::string const wall =
        std::string(BASE) +
        R"(    - { id: wall, type: body, physics: free, mass: 2000,
        shape: { type: box, size: [0.1, 2.0, 0.4] },
        pose: { position: [1.0, 0.0, 0.2] } }
)";
    Drive const drive =
        driveDynamic(wall, { 0.3_mps, 0.0_mps, 0.0_rad_per_s }, 5.0);
    // Wall face at 0.95, chassis front 0.31 ahead of the centre.
    EXPECT_LT(drive.end.position.x, 0.95 - 0.31 + 0.01);
    EXPECT_GT(drive.end.position.x, 0.95 - 0.31 - 0.05);
    EXPECT_NEAR(drive.end.position.x, drive.late.position.x, 0.005);
}

// -----------------------------------------------------------------------------
//! A load of 20 kg on the deck: the base carries it at nearly the same speed.
TEST(Locomotion, DynamicBaseCarriesALoad)
{
    std::string const load =
        std::string(BASE) +
        R"(    - { id: load, type: body, physics: free, mass: 20,
        shape: { type: box, size: [0.3, 0.2, 0.2] },
        pose: { position: [0.0, 0.0, 0.33] } }
)";
    Drive const empty =
        driveDynamic(BASE, { 0.3_mps, 0.0_mps, 0.0_rad_per_s }, 3.0);
    Drive const loaded =
        driveDynamic(load, { 0.3_mps, 0.0_mps, 0.0_rad_per_s }, 3.0);
    double const gone = empty.end.position.x - empty.start.position.x;
    double const carried = loaded.end.position.x - loaded.start.position.x;
    EXPECT_GT(carried, 0.9 * gone);
    EXPECT_NEAR(loaded.end.position.z, loaded.start.position.z, 0.01);
}

// -----------------------------------------------------------------------------
//! Dynamic: the rollers go on the wheels of the URDF, placed by the robot
//! file. A robot file that does not match its URDF (a wheel elsewhere, a
//! joint that turns the other way) is refused at the start, never a base
//! that drives wrong.
TEST(Locomotion, DynamicRefusesARobotFileThatDoesNotMatchItsUrdf)
{
    auto world = [](std::string const& p_drive)
    {
        return R"(
world:
  id: floor
  entities:
    - id: base
      type: robot
      model: robotik.robots.generic.holonomic.mecanum
      pose: { position: [0, 0, 0.1] }
      actuators:
        drive: { type: mobile_base, kinematics: mecanum, radius: 0.1,
                 half_track: 0.25,
                 joints: [front_left_joint, front_right_joint,
                          rear_left_joint, rear_right_joint], )" +
               p_drive + " }\n";
    };
    auto errorAtStart = [](std::string const& p_world)
    {
        compages::world::World scene;
        try
        {
            robotik::Simulation simulation(
                scene,
                robotik::require(
                    load(p_world.c_str(), "{ locomotion: dynamic }")));
        }
        catch (std::runtime_error const& p_error)
        {
            return std::string(p_error.what());
        }
        return std::string();
    };
    EXPECT_EQ(errorAtStart(world("half_length: 0.22")), "");
    EXPECT_THAT(errorAtStart(world("half_length: 0.30")),
                HasSubstr("80 mm away from where the mobile base puts"));
    EXPECT_THAT(errorAtStart(world("half_length: 0.22, "
                                   "reversed: [front_left_joint]")),
                HasSubstr("'front_left_joint' turns the other way"));
}

namespace
{
//! A Mecanum base that carries an arm on its deck.
char const* const CARRIER = R"(
world:
  id: floor
  entities:
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
    - id: arm
      use: robotik.robots.generic.arm6.arm_6axis
      attach: { parent: base.base_link, transform: { position: [0, 0, 0.12] } }
)";

// -----------------------------------------------------------------------------
//! Where the deck of @p p_base holds the arm.
robotik::Vector3 deckOf(robotik::RobotRuntime const& p_base)
{
    robotik::Pose const& pose = p_base.getTrueBase().pose;
    return pose.position + pose.rotation * robotik::Vector3(0.0, 0.0, 0.12);
}
} // namespace

// -----------------------------------------------------------------------------
//! A robot on a robot is read from attach, and refused when its carrier is
//! not a robot declared before it.
TEST(Locomotion, ReadsARobotOnARobot)
{
    EXPECT_EQ(errorOf(CARRIER, ""), "");
    char const* const late = R"(
world:
  id: floor
  entities:
    - id: arm
      use: robotik.robots.generic.arm6.arm_6axis
      attach: { parent: base.base_link }
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
)";
    EXPECT_THAT(errorOf(late, ""), HasSubstr("must come before"));
}

// -----------------------------------------------------------------------------
//! Kinematic: the base carries the arm exactly, and the joints of the arm
//! follow their commands without physics.
TEST(Locomotion, KinematicBaseCarriesAnArm)
{
    compages::world::World world;
    robotik::Simulation simulation(world, robotik::require(load(CARRIER, "")));
    robotik::RobotRuntime& base = simulation.cell().requireRuntime("base");
    robotik::RobotRuntime& arm = simulation.cell().requireRuntime("arm");
    EXPECT_EQ(simulation.cell().findCarrier(arm), &base);
    auto& drive = base.robot().requireActuator<robotik::MobileBase>("drive");
    robotik::JointSet& joints = arm.robot().getJoints();
    robotik::JointId const shoulder = joints.find("joint1");
    for (int step = 0; step < 100; ++step)
    {
        (void)drive.drive({ 0.3_mps, 0.0_mps, 0.4_rad_per_s });
        joints.spin(shoulder, 0.5);
        simulation.step(0.01_s);
    }
    EXPECT_GT(base.getTrueBase().pose.position.x, 0.2);
    EXPECT_LT(robotik::norm(arm.getTrueBase().pose.position - deckOf(base)),
              1e-9);
    EXPECT_NEAR(joints.getPosition(shoulder), 0.5, 1e-6);
}

// -----------------------------------------------------------------------------
//! Dynamic: MuJoCo hangs the arm from the deck in one model. The arm body
//! that MuJoCo moves is where the team puts the arm base, and its joints
//! turn by their motors.
TEST(Locomotion, DynamicBaseCarriesAnArmInOneModel)
{
    compages::world::World world;
    robotik::Simulation simulation(
        world, robotik::require(load(CARRIER, "{ locomotion: dynamic }")));
    robotik::RobotRuntime& base = simulation.cell().requireRuntime("base");
    robotik::RobotRuntime& arm = simulation.cell().requireRuntime("arm");
    auto& drive = base.robot().requireActuator<robotik::MobileBase>("drive");
    robotik::JointSet& joints = arm.robot().getJoints();
    robotik::JointId const shoulder = joints.find("joint1");
    for (int step = 0; step < 100; ++step)
    {
        (void)drive.drive({ 0.0_mps, 0.3_mps, 0.0_rad_per_s });
        joints.spin(shoulder, 0.5);
        simulation.step(0.01_s);
    }
    EXPECT_GT(base.getTrueBase().pose.position.y, 0.15);
    std::optional<robotik::Pose> const body =
        base.getPhysics()->bodyPose("arm/base_link");
    ASSERT_TRUE(body);
    // MuJoCo computes the body poses before it integrates a sub-step: they
    // lag the free joint of the base by one sub-step (0.3 m/s x 1 ms).
    EXPECT_LT(robotik::norm(body->position - arm.getTrueBase().pose.position),
              1e-3);
    EXPECT_LT(robotik::norm(arm.getTrueBase().pose.position - deckOf(base)),
              1e-9);
    // The motor drives the inertia of the whole arm with a proportional
    // speed loop: it turns, slower than its command.
    EXPECT_GT(joints.getPosition(shoulder), 0.1);
    EXPECT_LT(joints.getPosition(shoulder), 0.5);
}
