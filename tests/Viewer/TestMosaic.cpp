// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Several simulations side by side in one picture (robotik::Mosaic).
// Skipped on a computer that cannot make an OpenGL context without a window.

#include "main.hpp"

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Viewer/Mosaic.hpp"
#include "RobotIK/Viewer/OffscreenGpu.hpp"
#include "RobotIK/Viewer/Viewer.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <optional>
#include <type_traits>

// The context owners move out of open(). Scenes and mosaics stay in place.
static_assert(!std::is_copy_constructible_v<robotik::Viewer>);
static_assert(!std::is_copy_assignable_v<robotik::Viewer>);
static_assert(std::is_nothrow_move_constructible_v<robotik::Viewer>);
static_assert(std::is_nothrow_move_assignable_v<robotik::Viewer>);
static_assert(!std::is_copy_constructible_v<robotik::OffscreenGpu>);
static_assert(!std::is_copy_assignable_v<robotik::OffscreenGpu>);
static_assert(std::is_nothrow_move_constructible_v<robotik::OffscreenGpu>);
static_assert(std::is_nothrow_move_assignable_v<robotik::OffscreenGpu>);
static_assert(!std::is_move_constructible_v<robotik::Mosaic>);
static_assert(!std::is_move_assignable_v<robotik::Mosaic>);
static_assert(!std::is_move_constructible_v<robotik::RenderedScene>);
static_assert(!std::is_move_assignable_v<robotik::RenderedScene>);

static char const* const ARM = R"(
id: arm
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis
)";

// -----------------------------------------------------------------------------
//! A scenario with one arm.
static robotik::Scenario armScenario()
{
    robotik::Scenario scenario;
    scenario.mission.id = "arm";
    scenario.cell =
        robotik::readWorld(robotik::ConfigNode::parse(ARM).take(), ".", testAssets()).take();
    return scenario;
}

// -----------------------------------------------------------------------------
//! @return The share of the pixels of columns [p_from, p_to) that have the
//!   colour of the gaps: 1 for an empty tile.
static double emptyShare(robotik::Image const& p_rgb, std::uint32_t p_from, std::uint32_t p_to)
{
    auto const& gap = robotik::Mosaic::GAP;
    auto channel = [](float p_value) { return static_cast<int>(p_value * 255.0F + 0.5F); };
    std::size_t empty = 0;
    for (std::uint32_t y = 0; y < p_rgb.getHeight(); ++y)
    {
        auto const* row = p_rgb.getRow<std::uint8_t>(y);
        for (std::uint32_t x = p_from; x < p_to; ++x)
        {
            if (std::abs(row[3U * x] - channel(gap[0])) <= 2 &&
                std::abs(row[3U * x + 1U] - channel(gap[1])) <= 2 &&
                std::abs(row[3U * x + 2U] - channel(gap[2])) <= 2)
            {
                ++empty;
            }
        }
    }
    return double(empty) / double(std::size_t(p_to - p_from) * p_rgb.getHeight());
}

// -----------------------------------------------------------------------------
TEST(Mosaic, EachSimulationTakesTheNextTile)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    robotik::Mosaic mosaic({ .columns = 2, .rows = 1 });
    ASSERT_EQ(mosaic.countTiles(), 2U);
    robotik::Seconds const now(0.0);

    std::optional<robotik::StandaloneSimulation> first(
        robotik::require(robotik::StandaloneSimulation::open(armScenario())));
    mosaic.attach(first->getFeed());
    ASSERT_NE(mosaic.getScene(0), nullptr);
    EXPECT_EQ(mosaic.getScene(1), nullptr);
    robotik::Image picture = robotik::require(mosaic.takePicture(now, 320, 120));
    EXPECT_LT(emptyShare(picture, 0, 158), 0.05);   // the arm and its floor
    EXPECT_GT(emptyShare(picture, 162, 320), 0.99); // nothing yet

    std::optional<robotik::StandaloneSimulation> second(
        robotik::require(robotik::StandaloneSimulation::open(armScenario())));
    mosaic.attach(second->getFeed());
    picture = robotik::require(mosaic.takePicture(now, 320, 120));
    EXPECT_LT(emptyShare(picture, 0, 158), 0.05);
    EXPECT_LT(emptyShare(picture, 162, 320), 0.05);
    EXPECT_GT(emptyShare(picture, 159, 161), 0.99); // the line between them

    // The simulations closed, and their scenes detached by themselves: the
    // next simulation starts again at the first tile, without forget().
    second.reset();
    first.reset();
    std::optional<robotik::StandaloneSimulation> third(
        robotik::require(robotik::StandaloneSimulation::open(armScenario())));
    mosaic.attach(third->getFeed());
    EXPECT_NE(mosaic.getScene(0), nullptr);
    EXPECT_EQ(mosaic.getScene(1), nullptr);
    picture = robotik::require(mosaic.takePicture(now, 320, 120));
    EXPECT_GT(emptyShare(picture, 162, 320), 0.99);
    mosaic.forget();
}

// -----------------------------------------------------------------------------
TEST(Mosaic, ARobotAloneStandsOnItsFloor)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    robotik::Mosaic mosaic({});
    robotik::StandaloneRobot robot = robotik::require(robotik::StandaloneRobot::open(
        repoFile("data/packs/robotik.robots.generic.arm6/robot_6axis.urdf").string(), {}));
    mosaic.attach(robot.getFeed());
    // The floor hangs from the world frame: it turns from z up (the URDF) to
    // the world of the view as the robot does, as in a cell.
    compages::Quatf const frame = robot.getWorld().lookup("world_frame").rotation();
    compages::Quatf const urdf = robot.getScene().getUrdfFrame();
    float dot = 0.0F;
    for (size_t i = 0; i < 4u; ++i)
    {
        dot += frame[i] * urdf[i];
    }
    EXPECT_NEAR(std::abs(dot), 1.0F, 1e-5F);
    mosaic.forget();
}
