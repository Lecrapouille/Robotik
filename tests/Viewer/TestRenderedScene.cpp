// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The 3D view of a simulation, drawn offscreen: an OpenGL context without a
// window (EGL). Skipped on a computer that cannot make one.

#include "main.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginCatalog.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/GPU/GPU.hpp"
#include "Compages/Headless/HeadlessContext.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <optional>

//! An arm with a camera on its wrist, and a red cube in front of it.
static char const* const VIEWED = R"(
id: viewed
entities:
  - id: robot
    use: robotik.robots.generic.arm6.arm_6axis_camera
  - id: red_cube
    type: prop
    kind: cube
    shape: { type: box, size: [0.04, 0.04, 0.04] }
    color: [0.9, 0.1, 0.1]
    mass: 0.05
    pose: { position: [0.40, 0.20, 0.02] }
)";

// ****************************************************************************
//! An OpenGL context without a window, and the GPU layer of Compages on it,
//! for one test; @c ready is false when the computer cannot make one.
// ****************************************************************************
struct OffscreenGpu
{
    // -----------------------------------------------------------------------------
    OffscreenGpu()
    {
        auto opened = compages::HeadlessContext::open();
        if (!opened)
        {
            why = opened.error();
            return;
        }
        context.emplace(std::move(opened.value()));
        if (auto started = compages::gpu::init(&compages::HeadlessContext::load); !started)
        {
            why = started.error();
            return;
        }
        // A test before may have built a scene with no GPU: its error waits
        // in the frame error channel of Compages, which is global.
        if (compages::gpu::hasFrameError())
        {
            (void)compages::gpu::takeFrameError();
        }
        ready = true;
    }

    // -----------------------------------------------------------------------------
    ~OffscreenGpu()
    {
        if (ready)
        {
            compages::gpu::shutdown();
        }
    }

    std::optional<compages::HeadlessContext> context;
    std::string why;
    bool ready = false;
};

// -----------------------------------------------------------------------------
//! @return How many pixels of an RGBA picture are not the background.
static std::size_t countDrawn(std::vector<std::byte> const& p_rgba)
{
    auto const& back = robotik::RenderedScene::BACKGROUND;
    auto channel = [](float p_value) { return static_cast<int>(p_value * 255.0F + 0.5F); };
    std::size_t drawn = 0;
    for (std::size_t i = 0; i + 3 < p_rgba.size(); i += 4)
    {
        int const red = std::to_integer<int>(p_rgba[i]);
        int const green = std::to_integer<int>(p_rgba[i + 1]);
        int const blue = std::to_integer<int>(p_rgba[i + 2]);
        if (std::abs(red - channel(back[0])) > 3 || std::abs(green - channel(back[1])) > 3 ||
            std::abs(blue - channel(back[2])) > 3)
        {
            ++drawn;
        }
    }
    return drawn;
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, DrawsTheSimulationAndTheRobotCamera)
{
    OffscreenGpu gpu;
    if (!gpu.ready)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.why;
    }
    {
        // The world, its view, then the simulation that draws into it.
        robotik::Scenario scenario;
        scenario.mission.id = "viewed";
        scenario.cell =
            robotik::readWorld(robotik::ConfigNode::parse(VIEWED).take(), ".", testAssets())
                .take();
        compages::world::World world;
        robotik::RenderedScene view(world);
        robotik::Simulation simulation(world, std::move(scenario), &view);
        view.frame(simulation.cell().worldFrame(), robotik::framingOf(nullptr));
        robotik::Result<void> const prepared = view.prepare();
        ASSERT_TRUE(prepared) << prepared.error();
        EXPECT_FALSE(view.hasGround());
        ASSERT_EQ(view.getCameras().size(), 1U);

        for (int i = 0; i < 10; ++i)
        {
            simulation.step(robotik::Seconds(0.01));
        }
        world.update(compages::world::ViewFrame{});

        // The view of the operator: the floor grid, the arm and the cube.
        compages::renderer::RenderTarget target;
        ASSERT_TRUE(target.resize(320U, 240U));
        view.getScene().render(view.getViewCamera(), target);
        auto pixels = target.readColor();
        ASSERT_TRUE(pixels);
        EXPECT_GT(countDrawn(pixels.value()), 320U * 240U / 10U);

        // The wrist camera draws its own picture, read by the robot code.
        robotik::Camera const& camera =
            simulation.cell().robot().requireSensor<robotik::Camera>("wrist_camera");
        robotik::CameraFrame frame;
        ASSERT_TRUE(view.getCameras().front()->capture(camera, frame));
        EXPECT_EQ(frame.rgb.getWidth(), camera.getIntrinsics().width);
        EXPECT_EQ(frame.rgb.getHeight(), camera.getIntrinsics().height);
    }
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, FramingFollowsThePluginManifest)
{
    using namespace robotik::literals;
    robotik::RenderedScene::Framing const none = robotik::framingOf(nullptr);
    EXPECT_TRUE(none.floor);
    EXPECT_FALSE(none.near_plane.has_value());
    EXPECT_FALSE(none.background.has_value());

    robotik::PluginPackage package;
    package.has_view = true;
    package.eye[0] = 3.0F;
    package.distance[1] = 50.0F;
    package.floor = false;
    package.has_background = true;
    package.background[2] = 1.0F;
    robotik::RenderedScene::Framing const asked = robotik::framingOf(&package);
    EXPECT_DOUBLE_EQ(asked.eye.x.value(), 3.0);
    EXPECT_DOUBLE_EQ(asked.farthest.value(), 50.0);
    EXPECT_FALSE(asked.floor);
    ASSERT_TRUE(asked.near_plane.has_value());
    EXPECT_FLOAT_EQ(static_cast<float>(asked.near_plane->value()), package.clip[0]);
    ASSERT_TRUE(asked.background.has_value());
    EXPECT_FLOAT_EQ(asked.background->z, 1.0F);
}
