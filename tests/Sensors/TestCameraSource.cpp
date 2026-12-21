// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Where the pictures of a camera come from: the perception level of the
// scenario decides, never the host (doc/concepts/12-simulated-and-real-sensors.md).
// A sensed level draws the cameras of the simulated world, a camera with a
// source of its own is never drawn, a host that cannot draw refuses a
// sensed scenario, and perception.blind is gone.

#include "main.hpp"
#include "DarkView.hpp"

#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <string>

//! An arm with a camera on its wrist, and a red cube in front of it.
static char const* const WORLD = R"(
id: watched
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
//! @return The scenario of the arm and the cube, at a perception level.
static robotik::Scenario watched(robotik::PerceptionFidelity p_level)
{
    robotik::Scenario scenario;
    scenario.mission.id = "watched";
    scenario.mission.perception.fidelity = p_level;
    scenario.cell =
        robotik::readWorld(robotik::ConfigNode::parse(WORLD).take(), ".", testAssets()).take();
    return scenario;
}

// -----------------------------------------------------------------------------
//! @return The wrist camera of an opened simulation.
static robotik::Camera const& wristOf(robotik::StandaloneSimulation const& p_run)
{
    return p_run.simulation().cell().robot().requireSensor<robotik::Camera>("wrist_camera");
}

// *****************************************************************************
//! A logic that gives the wrist camera a source of its own: a real camera
//! in the plugins (a USB webcam), here a gray picture.
// *****************************************************************************
class OwnCameraLogic final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission, robotik::SceneView* /*p_view*/) override
    {
        p_mission.cell().runtime().getSensors().find<robotik::Camera>("wrist_camera")->setSource(
            &m_gray);
    }

    //! A camera driver that always has a gray picture.
    struct Gray final: public robotik::FrameSource
    {
        // -----------------------------------------------------------------------------
        bool capture(robotik::Camera const& /*p_camera*/,
                     robotik::CameraFrame& p_frame) noexcept override
        {
            auto const& k = p_frame.intrinsics;
            p_frame.rgb.resize(k.width, k.height, robotik::PixelFormat::RGB8);
            std::ranges::fill(p_frame.rgb.getBytes(), std::uint8_t(128));
            return true;
        }
    } m_gray;
};

// -----------------------------------------------------------------------------
TEST(CameraSource, ASensedCameraNeedsAHostThatDraws)
{
    // robotik-run has no OpenGL: the run would be blind, so it does not load.
    auto opened = robotik::StandaloneSimulation::open(watched(robotik::PerceptionFidelity::Sensed));
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("'robot.wrist_camera'"), std::string::npos) << opened.error();
    EXPECT_NE(opened.error().find("perception.fidelity: truth"), std::string::npos)
        << opened.error();

    // A host that draws gives the camera a source.
    auto drawn = robotik::StandaloneSimulation::open(
        watched(robotik::PerceptionFidelity::Sensed), nullptr, DarkView::maker());
    ASSERT_TRUE(drawn) << drawn.error();
    EXPECT_NE(wristOf(drawn.value()).getSource(), nullptr);
}

// -----------------------------------------------------------------------------
TEST(CameraSource, ATruthScenarioDrawsNoCameraEvenWithAView)
{
    for (bool const view : { false, true })
    {
        auto opened = robotik::StandaloneSimulation::open(
            watched(robotik::PerceptionFidelity::Truth), nullptr,
            view ? DarkView::maker() : robotik::ViewMaker{});
        ASSERT_TRUE(opened) << opened.error();
        EXPECT_EQ(wristOf(opened.value()).getSource(), nullptr) << "view: " << view;
    }
}

// -----------------------------------------------------------------------------
TEST(CameraSource, TheViewDoesNotChangeTheRun)
{
    // The same truth scenario, with and without a view: the same beliefs and
    // the same frames (none) at each step.
    auto bare = robotik::require(
        robotik::StandaloneSimulation::open(watched(robotik::PerceptionFidelity::Truth)));
    auto viewed = robotik::require(robotik::StandaloneSimulation::open(
        watched(robotik::PerceptionFidelity::Truth), nullptr, DarkView::maker()));
    for (int i = 0; i < 50; ++i)
    {
        bare.step(robotik::Seconds(0.01));
        viewed.step(robotik::Seconds(0.01));
        robotik::WorldObject const* a = bare.simulation().mission().getBeliefs().find("red_cube");
        robotik::WorldObject const* b = viewed.simulation().mission().getBeliefs().find("red_cube");
        ASSERT_NE(a, nullptr);
        ASSERT_NE(b, nullptr);
        EXPECT_DOUBLE_EQ((a->position - b->position).norm(), 0.0) << "step " << i;
        EXPECT_EQ(wristOf(bare).countSamples(), wristOf(viewed).countSamples());
    }
}

// -----------------------------------------------------------------------------
TEST(CameraSource, ACameraWithItsOwnSourceIsNeverDrawn)
{
    // Sensed, without a view: the camera is real, so the scenario loads and
    // the pictures come from its source.
    OwnCameraLogic logic;
    auto opened = robotik::StandaloneSimulation::open(
        watched(robotik::PerceptionFidelity::Sensed), &logic);
    ASSERT_TRUE(opened) << opened.error();
    EXPECT_EQ(wristOf(opened.value()).getSource(), &logic.m_gray);

    // With a view, the simulator still leaves it alone.
    OwnCameraLogic other;
    auto viewed = robotik::StandaloneSimulation::open(
        watched(robotik::PerceptionFidelity::Sensed), &other, DarkView::maker());
    ASSERT_TRUE(viewed) << viewed.error();
    EXPECT_EQ(wristOf(viewed.value()).getSource(), &other.m_gray);
    for (int i = 0; i < 20; ++i)
    {
        viewed.value().step(robotik::Seconds(0.01));
    }
    EXPECT_TRUE(wristOf(viewed.value()).getFrame().valid);
}

// -----------------------------------------------------------------------------
TEST(CameraSource, PerceptionBlindIsRefusedWithTheFix)
{
    robotik::ScenarioSource source =
        robotik::loadScenarioSource(
            repoFile("demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml"))
            .take();
    ASSERT_TRUE(robotik::overrideValue(source, "scenario.perception.blind",
                                       robotik::ConfigNode("truth")));
    auto read = robotik::readScenario(source, testAssets());
    ASSERT_FALSE(read);
    EXPECT_NE(read.error().find("perception.blind is removed"), std::string::npos) << read.error();
    EXPECT_NE(read.error().find("perception.fidelity"), std::string::npos) << read.error();
}
