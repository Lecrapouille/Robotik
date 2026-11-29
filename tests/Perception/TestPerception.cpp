// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Autonomy/Perception/Detector.hpp"
#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Autonomy/Perception/WorldModel.hpp"

#include "Compages/World/World.hpp"

#include <numbers>

/// Camera 1 m above the base origin, looking down.
static robotik::Pose downward()
{
    return { { 0.0, 0.0, 1.0 },
             robotik::Quaternion::fromAngleAxis(
                 robotik::Radians(std::numbers::pi), { 1.0, 0.0, 0.0 }) };
}

/// Gray image of the right size, counts captures.
class FlatSource final: public robotik::FrameSource
{
public:

    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) override
    {
        auto const& intrinsics = p_camera.intrinsics();
        p_frame.rgb.resize(
            intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
        for (std::uint8_t& byte : p_frame.rgb.bytes())
        {
            byte = 128U;
        }
        ++captures;
        return true;
    }

    int captures = 0;
};

/// Reports one object at a fixed pixel.
class FixedDetector final: public robotik::Detector
{
public:

    explicit FixedDetector(std::array<float, 2> p_center) : m_center(p_center)
    {
    }

    void detect(robotik::CameraFrame const&,
                robotik::Detections& p_detections) override
    {
        robotik::Detection detection;
        detection.label = "cube";
        detection.confidence = 0.9F;
        detection.center = m_center;
        p_detections.items.push_back(detection);
    }

private:

    std::array<float, 2> m_center;
};

TEST(Random, SeedsAreReplayableAndIndependent)
{
    robotik::Seed const master{ 42 };
    EXPECT_EQ(master.derive("world"), master.derive("world"));
    EXPECT_NE(master.derive("world").value, master.derive("faults").value);
    EXPECT_NE(master.derive(0U).value, master.derive(1U).value);

    robotik::Random a(master.derive("world"));
    robotik::Random b(master.derive("world"));
    for (int i = 0; i < 100; ++i)
    {
        double const x = a.uniform(-1.0, 1.0);
        EXPECT_EQ(x, b.uniform(-1.0, 1.0));
        EXPECT_GE(x, -1.0);
        EXPECT_LT(x, 1.0);
    }
}

TEST(Pose, ComposeAndInvert)
{
    robotik::Pose const pose{
        { 1.0, 2.0, 3.0 },
        robotik::Quaternion::fromRpy(
            robotik::Radians(0.1), robotik::Radians(0.2), robotik::Radians(0.3))
    };
    robotik::Pose const identity = pose * pose.inverse();
    EXPECT_NEAR(robotik::norm(identity.position), 0.0, 1e-12);
    EXPECT_NEAR(std::abs(identity.rotation.w), 1.0, 1e-12);
    robotik::Vector3 const point{ 0.5, -0.2, 0.1 };
    robotik::Vector3 const back = pose.inverse() * (pose * point);
    EXPECT_NEAR(robotik::norm(back - point), 0.0, 1e-12);
    EXPECT_NEAR(
        robotik::yaw(robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                                  robotik::Radians(0.0),
                                                  robotik::Radians(0.7)))
            .value(),
        0.7,
        1e-12);
}

TEST(CameraIntrinsics, RayAndProjectAreInverse)
{
    auto const intrinsics = robotik::CameraIntrinsics::fromFov(
        320U, 240U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
    EXPECT_NEAR(
        intrinsics.fov().value(), 70.0 * std::numbers::pi / 180.0, 1e-12);
    robotik::Vector3 const ray = intrinsics.ray(40.0, 200.0);
    auto const pixel = intrinsics.project(ray * 2.0);
    ASSERT_TRUE(pixel);
    EXPECT_NEAR((*pixel)[0], 40.0, 1e-9);
    EXPECT_NEAR((*pixel)[1], 200.0, 1e-9);
    EXPECT_FALSE(intrinsics.project({ 0.0, 0.0, -1.0 }));
}

TEST(Camera, SamplesAtItsFrequencyFromItsSource)
{
    compages::world::World world;
    robotik::RobotRuntime robot(
        world, assetFile("robotik.robots.simple_revolute_robot"));
    robotik::CameraDesc config;
    config.frequency = 10.0;
    config.mount = downward();
    auto& camera = robot.addSensor<robotik::Camera>("camera", config);
    EXPECT_TRUE(robot.getResources().available("camera"));

    robot.step(robotik::Seconds(0.01));
    EXPECT_EQ(camera.samples(), 0U) << "no source, no frame";

    FlatSource source;
    camera.source(&source);
    int frames = 0;
    camera.onFrame([&frames](robotik::CameraFrame const&) noexcept
                   { ++frames; });
    for (int i = 0; i < 100; ++i)
    {
        robot.step(robotik::Seconds(0.01));
    }
    EXPECT_NEAR(source.captures, 10, 1);
    EXPECT_EQ(frames, source.captures);
    EXPECT_EQ(camera.frame().rgb.width(), config.intrinsics.width);

    robot.getResources().fail("camera");
    int const before = source.captures;
    for (int i = 0; i < 50; ++i)
    {
        robot.step(robotik::Seconds(0.01));
    }
    EXPECT_EQ(source.captures, before) << "a failed camera does not capture";
}

TEST(WorldModel, MonocularDetectionLandsOnTheTopPlane)
{
    robotik::CameraFrame frame;
    frame.pose = downward();
    frame.intrinsics = robotik::CameraIntrinsics::fromFov(
        320U, 240U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
    frame.stamp = robotik::Seconds(1.0);

    // Top center of a cube at (0.3, 0.1), 4 cm high, seen by the camera.
    robotik::Vector3 const top{ 0.3, 0.1, 0.04 };
    auto const pixel = frame.intrinsics.project(frame.pose.inverse() * top);
    ASSERT_TRUE(pixel);

    robotik::PerceptionPipeline pipeline;
    pipeline.add<FixedDetector>(std::array<float, 2>{
        static_cast<float>((*pixel)[0]), static_cast<float>((*pixel)[1]) });
    robotik::WorldModel beliefs;
    beliefs.add("cube", { 0.25, 0.15, 0.02 }, { 0.04, 0.04, 0.04 });
    EXPECT_FALSE(observed(*beliefs.find("cube")));

    beliefs.update(pipeline.process(frame));
    robotik::WorldObject const* cube = beliefs.find("cube");
    ASSERT_NE(cube, nullptr);
    EXPECT_TRUE(observed(*cube));
    EXPECT_NEAR(cube->position.x, 0.3, 1e-3);
    EXPECT_NEAR(cube->position.y, 0.1, 1e-3);
    EXPECT_NEAR(cube->position.z, 0.02, 1e-9);
    EXPECT_EQ(cube->seen, robotik::Seconds(1.0));
}

TEST(WorldModel, GateRejectsOutliers)
{
    robotik::WorldModel beliefs;
    beliefs.gate(0.1);
    beliefs.add("cube", { 0.4, 0.2, 0.02 }, { 0.04, 0.04, 0.04 });
    EXPECT_TRUE(beliefs.observe(
        "cube", { 0.43, 0.18, 0.5 }, 1.0F, robotik::Seconds(1.0)));
    EXPECT_NEAR(beliefs.find("cube")->position.z, 0.02, 1e-9);
    EXPECT_FALSE(beliefs.observe(
        "cube", { 0.0, 0.0, 0.02 }, 1.0F, robotik::Seconds(2.0)));
    EXPECT_NEAR(beliefs.find("cube")->position.x, 0.43, 1e-9);
    EXPECT_EQ(beliefs.find("cube")->observations, 1U);
    EXPECT_FALSE(beliefs.observe("unknown", {}, 1.0F, robotik::Seconds(2.0)));
}

// ----------------------------------------------------------------------------
TEST(WorldModel, APersonHasASmoothedVelocity)
{
    robotik::WorldModel beliefs;
    EXPECT_EQ(beliefs.findPerson("visitor"), nullptr);
    // Walks toward the origin at 1 m/s along -x, seen every 0.1 s.
    for (int i = 0; i <= 10; ++i)
    {
        beliefs.observePerson("visitor", { 5.0 - 0.1 * i, 0.0, 0.0 }, 0.9F,
                              robotik::Seconds(0.1 * i));
    }
    robotik::WorldPerson const* person = beliefs.findPerson("visitor");
    ASSERT_NE(person, nullptr);
    EXPECT_EQ(person->observations, 11U);
    EXPECT_NEAR(person->velocity.x, -1.0, 1e-9);
    EXPECT_NEAR(robotik::approachSpeed(*person, robotik::Vector3::ZERO), 1.0, 1e-9);
    EXPECT_NEAR(robotik::floorDistance(*person, robotik::Vector3::ZERO), 4.0, 1e-9);
    // Seen from behind it, the person goes away.
    EXPECT_NEAR(robotik::approachSpeed(*person, { 10.0, 0.0, 0.0 }), -1.0, 1e-9);
    // Passes sideways: no approach.
    EXPECT_NEAR(robotik::approachSpeed(*person, { 4.0, 3.0, 0.0 }), 0.0, 1e-9);
    beliefs.forgetPerson("visitor");
    EXPECT_TRUE(beliefs.persons().empty());
}

TEST(Localization, RecoversTheRobotPoseFromALandmark)
{
    robotik::Pose const robot{
        { 1.0, -0.5, 0.0 },
        robotik::Quaternion::fromRpy(
            robotik::Radians(0.0), robotik::Radians(0.0), robotik::Radians(0.4))
    };
    robotik::Pose const camera{ { 0.1, 0.0, 0.2 },
                                robotik::Quaternion::fromRpy(
                                    robotik::Radians(-2.0),
                                    robotik::Radians(0.0),
                                    robotik::Radians(-1.57)) };
    robotik::Landmark const tag{
        3, { { 1.4, -0.3, 0.0 }, robotik::Quaternion{} }
    };

    robotik::Detections detections;
    detections.camera = camera;
    robotik::Detection detection;
    detection.label = "tag";
    detection.id = 3;
    detection.pose = (robot * camera).inverse() * tag.pose;
    detections.items.push_back(detection);

    auto const found = robotik::localize(detections, std::span(&tag, 1U));
    ASSERT_TRUE(found);
    EXPECT_EQ(found->landmarks, 1U);
    EXPECT_NEAR(
        robotik::norm(found->pose.position - robot.position), 0.0, 1e-9);
    EXPECT_NEAR(robotik::yaw(found->pose.rotation).value(), 0.4, 1e-9);
}
