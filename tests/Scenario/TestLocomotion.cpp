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
#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Simulation/Backends/Kinematic/KinematicBase.hpp"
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
} // namespace

// -----------------------------------------------------------------------------
//! The level is read, the default is kinematic, and a level that is not
//! built is a load error, never a silent fall back.
TEST(Locomotion, ReadsTheLevelAndRefusesWhatIsNotBuilt)
{
    auto const none = robotik::require(load(BASE, ""));
    EXPECT_FALSE(none.cell.physics.locomotion);
    EXPECT_EQ(robotik::locomotionOf(none.cell.physics),
              robotik::LocomotionFidelity::Kinematic);

    auto const ideal = robotik::require(load(BASE, "{ locomotion: ideal }"));
    EXPECT_EQ(robotik::locomotionOf(ideal.cell.physics),
              robotik::LocomotionFidelity::Ideal);

    EXPECT_THAT(errorOf(BASE, "{ locomotion: dynamic }"),
                HasSubstr("dynamic is not available yet"));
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
