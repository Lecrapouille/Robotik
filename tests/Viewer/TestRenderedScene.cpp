// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// The 3D view of a simulation: opened with the simulation, drawn offscreen
// (an OpenGL context without a window, EGL). The tests that draw are skipped
// on a computer that cannot make one.

#include "main.hpp"

#include "RobotIK/Simulation/Package/Plugin/PluginCatalog.hpp"
#include "RobotIK/Simulation/Package/StandaloneMission.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Viewer/OffscreenGpu.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/GPU/Errors.hpp"
#include "Compages/GPU/Statistics.hpp"
#include "Compages/Renderer/Components/MeshRenderer.hpp"
#include "Compages/World/Controllers/Controls.hpp"

#include <gtest/gtest.h>

#include <memory>

#include <cstddef>
#include <cstdlib>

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

// -----------------------------------------------------------------------------
//! @return The scenario of the arm and the cube.
static robotik::Scenario viewedScenario()
{
    robotik::Scenario scenario;
    scenario.mission.id = "viewed";
    scenario.cell =
        robotik::readWorld(robotik::ConfigNode::parse(VIEWED).take(), ".", testAssets()).take();
    return scenario;
}

// -----------------------------------------------------------------------------
//! @return How many pixels of an RGB picture are not the background.
static std::size_t countDrawn(robotik::Image const& p_rgb)
{
    auto const& back = robotik::RenderedScene::BACKGROUND;
    auto channel = [](float p_value) { return static_cast<int>(p_value * 255.0F + 0.5F); };
    std::size_t drawn = 0;
    for (std::uint32_t y = 0; y < p_rgb.getHeight(); ++y)
    {
        auto const* row = p_rgb.getRow<std::uint8_t>(y);
        for (std::uint32_t x = 0; x < p_rgb.getWidth(); ++x)
        {
            if (std::abs(row[3U * x] - channel(back[0])) > 3 ||
                std::abs(row[3U * x + 1U] - channel(back[1])) > 3 ||
                std::abs(row[3U * x + 2U] - channel(back[2])) > 3)
            {
                ++drawn;
            }
        }
    }
    return drawn;
}

// -----------------------------------------------------------------------------
//! @return How many entities of @p_world have a mesh to draw.
static std::size_t countMeshes(compages::world::World& p_world)
{
    std::size_t meshes = 0;
    p_world.each<compages::renderer::MeshRenderer>(
        [&meshes](compages::world::EntityId, compages::renderer::MeshRenderer&) { ++meshes; });
    return meshes;
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, DrawsTheSimulationAndTheRobotCamera)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    // The simulation opens headless; the view attaches to its feed before
    // the first step.
    auto opened = robotik::StandaloneSimulation::open(viewedScenario());
    ASSERT_TRUE(opened) << opened.error();
    robotik::StandaloneSimulation& run = opened.value();
    auto view = std::make_unique<robotik::RenderedScene>(run.getWorld());
    view->attach(run.getFeed());
    EXPECT_TRUE(view->isAttached());
    EXPECT_FALSE(view->hasGround());
    ASSERT_EQ(view->getCameras().size(), 1U);
    // start() gave the camera of the view its rig.
    EXPECT_NE(view->getScene().world().routines().find<compages::world::Rig>(
                  view->getViewCamera()),
              nullptr);

    for (int i = 0; i < 10; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }

    // The view of the operator: the floor grid, the arm and the cube.
    auto picture = view->takePicture(run.simulation().time(), 320U, 240U);
    ASSERT_TRUE(picture) << picture.error();
    EXPECT_EQ(picture.value().getWidth(), 320U);
    EXPECT_GT(countDrawn(picture.value()), 320U * 240U / 10U);

    // The wrist camera draws its own picture after a step, read by the robot
    // code at the next sample.
    robotik::Camera const& camera =
        run.simulation().cell().robot().requireSensor<robotik::Camera>("wrist_camera");
    robotik::CameraFrame const& frame = camera.getFrame();
    ASSERT_TRUE(frame.valid);
    EXPECT_GT(frame.stamp.value(), 0.0);
    EXPECT_EQ(frame.rgb.getWidth(), camera.getIntrinsics().width);
    EXPECT_EQ(frame.rgb.getHeight(), camera.getIntrinsics().height);
    EXPECT_TRUE(view->getCameras().front()->getTarget().valid());
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, CameraFrameShowsTheTimeItWasDrawn)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    auto opened = robotik::StandaloneSimulation::open(viewedScenario());
    ASSERT_TRUE(opened) << opened.error();
    robotik::StandaloneSimulation& run = opened.value();
    auto view = std::make_unique<robotik::RenderedScene>(run.getWorld());
    view->attach(run.getFeed());
    robotik::Camera const& camera =
        run.simulation().cell().robot().requireSensor<robotik::Camera>("wrist_camera");
    robotik::CameraFrame const& frame = camera.getFrame();

    // Drawn at each step: the scene follows the robot before the sample,
    // so the picture taken is of the step that takes it.
    for (int i = 0; i < 5; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }
    ASSERT_TRUE(frame.valid);
    std::uint64_t const sequence = frame.sequence;
    for (int i = 0; i < 20 && frame.sequence == sequence; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }
    ASSERT_GT(frame.sequence, sequence);
    EXPECT_DOUBLE_EQ(frame.stamp.value(), run.simulation().time().value());

    // Drawn after the steps (a pool): the picture shows the world of the
    // last step before the drawing, and says so, not the time of the
    // sample that takes it.
    run.getFeed().setDeferred(true);
    for (int i = 0; i < 20; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }
    robotik::Seconds const drawn = run.simulation().time();
    robotik::Pose const pose = frame.pose;
    run.getFeed().renderCameras();
    std::uint64_t const before = frame.sequence;
    for (int i = 0; i < 20 && frame.sequence == before; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }
    ASSERT_GT(frame.sequence, before) << "the picture drawn was never taken";
    EXPECT_DOUBLE_EQ(frame.stamp.value(), drawn.value());
    EXPECT_LT(frame.stamp.value(), run.simulation().time().value());
    // The arm holds its pose: the pose of then is near the last one given.
    EXPECT_NEAR((frame.pose.position - pose.position).norm(), 0.0, 1e-3);
}

// -----------------------------------------------------------------------------
//! @return True when an entity has a child that carries a mesh.
static bool hasMesh(compages::world::Entity p_entity)
{
    bool found = false;
    p_entity.children([&found](compages::world::Entity p_child)
                      { found = found || p_child.has<compages::renderer::MeshRenderer>(); });
    return found;
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, AViewMadeAfterTheWorldDrawsIt)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    // The world is built headless: the links and the cube carry what they
    // look like as data, and nothing is drawn.
    robotik::Scenario scenario = viewedScenario();
    scenario.mission.perception.fidelity = robotik::PerceptionFidelity::Truth;
    auto opened = robotik::StandaloneSimulation::open(std::move(scenario));
    ASSERT_TRUE(opened) << opened.error();
    robotik::RoboticCell& cell = opened.value().simulation().cell();
    compages::world::Entity const cube = cell.entity("red_cube");
    EXPECT_FALSE(hasMesh(cube));

    // A view attached now finds the arm and the cube in the world.
    robotik::RenderedScene view(cell.getWorld());
    robotik::ViewFraming framing;
    framing.floor = false;
    opened.value().getFeed().setFraming(framing);
    view.attach(opened.value().getFeed());
    EXPECT_TRUE(hasMesh(cube));
    auto picture = view.takePicture(cell.time(), 160U, 120U);
    ASSERT_TRUE(picture) << picture.error();
    // No floor: the arm and the cube alone cover about 2 % of the picture.
    EXPECT_GT(countDrawn(picture.value()), 160U * 120U / 100U);

    // An entity added during the run is drawn after the next step.
    robotik::ecs::Shape beam;
    beam.name = "beam";
    compages::world::Entity const added = cell.decorate(beam);
    EXPECT_FALSE(hasMesh(added));
    opened.value().step(robotik::Seconds(0.01));
    EXPECT_TRUE(hasMesh(added));

    // One entity goes and another comes in the same step, the number of
    // entities the same: the new one is drawn too.
    compages::world::World& world = cell.getWorld();
    std::size_t const living = world.living();
    world.destroy(added.id()); // the beam and its mesh
    robotik::ecs::Shape post;
    post.name = "post";
    compages::world::Entity const replaced = cell.decorate(post);
    (void)world.entity("filler");
    ASSERT_EQ(world.living(), living);
    opened.value().step(robotik::Seconds(0.01));
    EXPECT_TRUE(hasMesh(replaced));
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, AttachesAndDetachesDuringTheRun)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    // A truth scenario runs headless for a while.
    robotik::Scenario scenario = viewedScenario();
    scenario.mission.perception.fidelity = robotik::PerceptionFidelity::Truth;
    auto owned = std::make_unique<robotik::StandaloneSimulation>(
        robotik::require(robotik::StandaloneSimulation::open(std::move(scenario))));
    robotik::StandaloneSimulation& run = *owned;
    for (int i = 0; i < 20; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }
    compages::world::World& world = run.getWorld();
    std::size_t const bare = world.living();
    ASSERT_EQ(countMeshes(world), 0U);
    std::size_t meshes = 0;

    // A window opens on it: the view draws the world as it is now.
    {
        robotik::RenderedScene view(run.getWorld());
        view.setFont({});
        view.setTrail("tool0");
        view.attach(run.getFeed());
        EXPECT_THROW(view.setFont({}), std::logic_error);
        view.setTrail("");
        auto picture = view.takePicture(run.simulation().time(), 160U, 120U);
        ASSERT_TRUE(picture) << picture.error();
        EXPECT_GT(countDrawn(picture.value()), 160U * 120U / 10U);
        meshes = countMeshes(world);
        EXPECT_GT(meshes, 0U);
        // One view per world: its meshes name the assets of its scene.
        EXPECT_THROW(robotik::RenderedScene{ world }, std::logic_error);

        // The window closes: the run goes on without it.
        view.detach();
        EXPECT_FALSE(view.isAttached());
        // Attached again, the view draws nothing twice.
        view.attach(run.getFeed());
        EXPECT_EQ(countMeshes(world), meshes);
        view.detach();
        run.step(robotik::Seconds(0.01));
    }
    // The view is gone and took back what it put in the world.
    EXPECT_EQ(world.living(), bare);
    EXPECT_EQ(countMeshes(world), 0U);
    // The view is gone: the steps do not reach it.
    for (int i = 0; i < 20; ++i)
    {
        run.step(robotik::Seconds(0.01));
    }

    // Another window attaches later; then the simulation closes first: the
    // view stays, and refuses to draw a world that is gone.
    auto later = std::make_unique<robotik::RenderedScene>(run.getWorld());
    later->attach(run.getFeed());
    // It draws the whole world again, with its own meshes.
    EXPECT_EQ(countMeshes(world), meshes);
    auto again = later->takePicture(run.simulation().time(), 160U, 120U);
    ASSERT_TRUE(again) << again.error();
    EXPECT_GT(countDrawn(again.value()), 160U * 120U / 10U);
    owned.reset();
    EXPECT_FALSE(later->isAttached());
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, ADetachedViewOutlivesItsSimulation)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    auto truth = []()
    {
        robotik::Scenario scenario = viewedScenario();
        scenario.mission.perception.fidelity = robotik::PerceptionFidelity::Truth;
        return robotik::require(robotik::StandaloneSimulation::open(std::move(scenario)));
    };
    auto owned = std::make_unique<robotik::StandaloneSimulation>(truth());
    auto view = std::make_unique<robotik::RenderedScene>(owned->getWorld());
    view->attach(owned->getFeed());
    owned->step(robotik::Seconds(0.01));

    // The window detaches, then the simulation closes: the view learns it,
    // refuses to attach again, and its destructor leaves the world that is
    // gone alone (ASan sees a use of the freed world).
    view->detach();
    owned.reset();
    robotik::StandaloneSimulation other = truth();
    EXPECT_THROW(view->attach(other.getFeed()), std::logic_error);
    view.reset();

    // The closed world no longer counts as viewed: a new world, perhaps at
    // the same address, takes a view.
    robotik::RenderedScene fresh(other.getWorld());
    fresh.attach(other.getFeed());
    EXPECT_TRUE(fresh.isAttached());
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, StepsWithoutDrawing)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    // A truth scenario: the robot camera is not drawn, as headless.
    robotik::Scenario scenario = viewedScenario();
    scenario.mission.perception.fidelity = robotik::PerceptionFidelity::Truth;
    auto opened = robotik::StandaloneSimulation::open(std::move(scenario));
    ASSERT_TRUE(opened) << opened.error();
    auto view = std::make_unique<robotik::RenderedScene>(opened.value().getWorld());
    view->attach(opened.value().getFeed());
    EXPECT_TRUE(view->getCameras().empty());
    robotik::Camera const& camera =
        opened.value().simulation().cell().robot().requireSensor<robotik::Camera>("wrist_camera");
    EXPECT_EQ(camera.getSource(), nullptr);

    // The steps and the paint draw nothing: the GPU waits for a picture.
    using namespace robotik::literals;
    robotik::RoboticCell& cell = opened.value().simulation().cell();
    compages::world::Entity const cube = cell.entity("red_cube");
    cell.openCanvas(cube, 0.04_m, 0.04_m);
    compages::gpu::resetFrameStatistics();
    for (int i = 0; i < 10; ++i)
    {
        opened.value().step(robotik::Seconds(0.01));
        cell.ink(cube, 0.0_m, 0.0_m, { 0.1F, 0.2F, 0.9F });
    }
    EXPECT_EQ(compages::gpu::frameStatistics().passes, 0U);
    EXPECT_EQ(compages::gpu::frameStatistics().draw_calls, 0U);
    EXPECT_FALSE(compages::gpu::hasFrameError());

    // The picture sends the sheet and its paint, then draws.
    auto picture = view->takePicture(opened.value().simulation().time(), 160U, 120U);
    ASSERT_TRUE(picture) << picture.error();
    EXPECT_GT(compages::gpu::frameStatistics().draw_calls, 0U);
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, MissionOpensWithItsView)
{
    auto gpu = robotik::OffscreenGpu::open();
    if (!gpu)
    {
        GTEST_SKIP() << "no OpenGL context without a window: " << gpu.error();
    }
    // The path of a SimulationEnvironment: a cell and its mission, with a
    // view (the mission is sensed: the view draws its camera too).
    auto opened = robotik::StandaloneMission::open(viewedScenario().cell, {}, nullptr);
    ASSERT_TRUE(opened) << opened.error();
    auto view = std::make_unique<robotik::RenderedScene>(opened.value().cell().getWorld());
    view->attach(opened.value().getFeed());
    EXPECT_NE(view->getScene().world().routines().find<compages::world::Rig>(
                  view->getViewCamera()),
              nullptr);
    opened.value().step(robotik::Seconds(0.01));
    auto picture = view->takePicture(opened.value().cell().time(), 160U, 120U);
    ASSERT_TRUE(picture) << picture.error();
    EXPECT_GT(countDrawn(picture.value()), 160U * 120U / 10U);
}

// -----------------------------------------------------------------------------
TEST(RenderedScene, FramingFollowsThePluginManifest)
{
    robotik::ViewFraming const none = robotik::framingOf(nullptr);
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
    robotik::ViewFraming const asked = robotik::framingOf(&package);
    EXPECT_DOUBLE_EQ(asked.eye.x.value(), 3.0);
    EXPECT_DOUBLE_EQ(asked.farthest.value(), 50.0);
    EXPECT_FALSE(asked.floor);
    ASSERT_TRUE(asked.near_plane.has_value());
    EXPECT_FLOAT_EQ(static_cast<float>(asked.near_plane->value()), package.clip[0]);
    ASSERT_TRUE(asked.background.has_value());
    EXPECT_FLOAT_EQ((*asked.background)[2], 1.0F);
}
