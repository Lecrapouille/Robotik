// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Autonomy/Perception/PersonTracker.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include "Compages/World/World.hpp"

#include <numbers>

// -----------------------------------------------------------------------------
//! Camera 1 m above the base origin, looking down.
static robotik::Pose downward()
{
    return { { 0.0, 0.0, 1.0 },
             robotik::Quaternion::fromAngleAxis(
                 robotik::Radians(std::numbers::pi), { 1.0, 0.0, 0.0 }) };
}

//! Gray image of the right size, counts captures.
class FlatSource final: public robotik::FrameSource
{
public:

    // -----------------------------------------------------------------------------
    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) noexcept override
    {
        auto const& intrinsics = p_camera.getIntrinsics();
        p_frame.rgb.resize(
            intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
        for (std::uint8_t& byte : p_frame.rgb.getBytes())
        {
            byte = 128U;
        }
        ++captures;
        return true;
    }

    int captures = 0;
};

//! Reports one object at a fixed pixel.
class FixedDetector final: public robotik::CameraDetector
{
public:

    // -----------------------------------------------------------------------------
    explicit FixedDetector(std::array<float, 2> p_center,
                           std::array<int, 4> p_box = { 0, 0, 0, 0 })
        : m_center(p_center), m_box(p_box)
    {
    }

    // -----------------------------------------------------------------------------
    void detect(robotik::CameraFrame const&,
                robotik::Detections& p_detections) override
    {
        robotik::Detection detection;
        detection.label = "cube";
        detection.confidence = 0.9F;
        detection.center = m_center;
        detection.box = m_box;
        p_detections.items.push_back(detection);
    }

private:

    std::array<float, 2> m_center;
    std::array<int, 4> m_box;
};

// -----------------------------------------------------------------------------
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

// -----------------------------------------------------------------------------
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

// -----------------------------------------------------------------------------
TEST(CameraIntrinsics, RayAndProjectAreInverse)
{
    auto const intrinsics = robotik::CameraIntrinsics::fromFov(
        320U, 240U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
    EXPECT_NEAR(
        intrinsics.getFov().value(), 70.0 * std::numbers::pi / 180.0, 1e-12);
    robotik::Vector3 const ray = intrinsics.getRay(40.0, 200.0);
    auto const pixel = intrinsics.project(ray * 2.0);
    ASSERT_TRUE(pixel);
    EXPECT_NEAR((*pixel)[0], 40.0, 1e-9);
    EXPECT_NEAR((*pixel)[1], 200.0, 1e-9);
    EXPECT_FALSE(intrinsics.project({ 0.0, 0.0, -1.0 }));
}

// -----------------------------------------------------------------------------
TEST(Camera, SamplesAtItsFrequencyFromItsSource)
{
    robotik::RobotRuntime robot(
        repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    robotik::CameraDesc config;
    config.frequency = robotik::Frequency(10.0);
    config.mount = downward();
    auto& camera = robot.addSensor<robotik::Camera>("camera", config);
    EXPECT_TRUE(robot.getResources().isAvailable("camera"));

    robot.activate();
    robot.step(robotik::Seconds(0.01));
    EXPECT_EQ(camera.countSamples(), 0U) << "no source, no frame";

    FlatSource source;
    camera.setSource(&source);
    int frames = 0;
    camera.onFrame([&frames](robotik::CameraFrame const&) noexcept
                   { ++frames; });
    for (int i = 0; i < 100; ++i)
    {
        robot.step(robotik::Seconds(0.01));
    }
    EXPECT_NEAR(source.captures, 10, 1);
    EXPECT_EQ(frames, source.captures);
    EXPECT_EQ(camera.getFrame().rgb.getWidth(), config.intrinsics.width);

    robot.getResources().fail("camera");
    int const before = source.captures;
    for (int i = 0; i < 50; ++i)
    {
        robot.step(robotik::Seconds(0.01));
    }
    EXPECT_EQ(source.captures, before) << "a failed camera does not capture";
}

// -----------------------------------------------------------------------------
//! The box, in pixels, of the top face of a 4 cm cube centred on @p p_top.
static std::array<int, 4> faceBox(robotik::CameraFrame const& p_frame,
                                  robotik::Vector3 const& p_top)
{
    std::array<int, 4> box{ 100000, 100000, -100000, -100000 };
    for (double const dx : { -0.02, 0.02 })
    {
        for (double const dy : { -0.02, 0.02 })
        {
            auto const pixel = p_frame.intrinsics.project(
                p_frame.pose.inverse() * (p_top + robotik::Vector3{ dx, dy, 0.0 }));
            box[0] = std::min(box[0], static_cast<int>(std::floor((*pixel)[0])));
            box[1] = std::min(box[1], static_cast<int>(std::floor((*pixel)[1])));
            box[2] = std::max(box[2], static_cast<int>(std::ceil((*pixel)[0])));
            box[3] = std::max(box[3], static_cast<int>(std::ceil((*pixel)[1])));
        }
    }
    return box;
}

// -----------------------------------------------------------------------------
TEST(Beliefs, MonocularDetectionLandsOnTheTopPlane)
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
    pipeline.add<FixedDetector>(
        std::array<float, 2>{ static_cast<float>((*pixel)[0]),
                              static_cast<float>((*pixel)[1]) },
        faceBox(frame, top));
    robotik::Beliefs beliefs;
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

// -----------------------------------------------------------------------------
TEST(Beliefs, AnObjectSeenInPartDoesNotMoveTheBelief)
{
    robotik::CameraFrame frame;
    frame.pose = downward();
    frame.intrinsics = robotik::CameraIntrinsics::fromFov(
        320U, 240U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
    frame.stamp = robotik::Seconds(1.0);
    robotik::Vector3 const top{ 0.3, 0.1, 0.04 };
    std::array<int, 4> box = faceBox(frame, top);

    // The gripper hides the left half of the cube: the centre of what is
    // seen moves right, and the box is half as wide as the face.
    box[0] = (box[0] + box[2]) / 2;
    auto const shifted = frame.intrinsics.project(
        frame.pose.inverse() * (top + robotik::Vector3{ 0.01, 0.0, 0.0 }));
    robotik::PerceptionPipeline pipeline;
    pipeline.add<FixedDetector>(
        std::array<float, 2>{ static_cast<float>((*shifted)[0]),
                              static_cast<float>((*shifted)[1]) },
        box);
    robotik::Beliefs beliefs;
    beliefs.add("cube", { 0.3, 0.1, 0.02 }, { 0.04, 0.04, 0.04 });
    beliefs.update(pipeline.process(frame));
    robotik::WorldObject const* cube = beliefs.find("cube");
    EXPECT_FALSE(observed(*cube));
    EXPECT_NEAR(cube->position.x, 0.3, 1e-9);

    // A cube whose face leaves the picture is not seen whole either (a wide
    // gate: only the picture refuses it).
    beliefs.setGate(robotik::Length(10.0));
    robotik::PerceptionPipeline border;
    border.add<FixedDetector>(std::array<float, 2>{ 1.0F, 120.0F },
                              std::array<int, 4>{ 0, 100, 20, 140 });
    beliefs.update(border.process(frame));
    EXPECT_FALSE(observed(*beliefs.find("cube")));
}

// -----------------------------------------------------------------------------
TEST(Beliefs, GateRejectsOutliers)
{
    robotik::Beliefs beliefs;
    beliefs.setGate(robotik::Length(0.1));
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
TEST(Beliefs, APersonHasASmoothedVelocity)
{
    robotik::Beliefs beliefs;
    EXPECT_EQ(beliefs.findPerson("visitor"), nullptr);
    // Walks toward the origin at 1 m/s along -x, seen every 0.1 s.
    for (int i = 0; i <= 10; ++i)
    {
        beliefs.observePerson("visitor",
                              { 5.0 - 0.1 * i, 0.0, 0.0 },
                              0.9F,
                              robotik::Seconds(0.1 * i));
    }
    robotik::WorldPerson const* person = beliefs.findPerson("visitor");
    ASSERT_NE(person, nullptr);
    EXPECT_EQ(person->observations, 11U);
    EXPECT_NEAR(person->velocity.x.value(), -1.0, 1e-9);
    EXPECT_NEAR(robotik::approachSpeed(*person, robotik::Vector3::ZERO).value(),
                1.0,
                1e-9);
    EXPECT_NEAR(robotik::floorDistance(*person, robotik::Vector3::ZERO).value(),
                4.0,
                1e-9);
    // Seen from behind it, the person goes away.
    EXPECT_NEAR(robotik::approachSpeed(*person, { 10.0, 0.0, 0.0 }).value(),
                -1.0,
                1e-9);
    // Passes sideways: no approach.
    EXPECT_NEAR(
        robotik::approachSpeed(*person, { 4.0, 3.0, 0.0 }).value(), 0.0, 1e-9);
    beliefs.forgetPerson("visitor");
    EXPECT_TRUE(beliefs.persons().empty());
}

// -----------------------------------------------------------------------------
//! A frame of people seen at @p p_points (optical frame = frame of the
//! beliefs), each with confidence @p p_confidence.
static robotik::Detections
peopleAt(double p_time,
         std::vector<robotik::Vector3> const& p_points,
         float p_confidence = 0.9F)
{
    robotik::Detections frame;
    frame.stamp = robotik::Seconds(p_time);
    for (robotik::Vector3 const& point : p_points)
    {
        robotik::Detection& person = frame.items.emplace_back();
        person.label = robotik::PERSON_LABEL;
        person.confidence = p_confidence;
        person.position = point;
    }
    return frame;
}

// ----------------------------------------------------------------------------
TEST(PersonTracker, KeepsTheIdOfAPersonHiddenForAFewFrames)
{
    robotik::PersonTracker tracker;
    robotik::Beliefs beliefs;
    double const dt = 1.0 / 30.0;
    for (int i = 0; i < 40; ++i)
    {
        // Walks along +x at 1 m/s; hidden from frame 20 to 24.
        std::vector<robotik::Vector3> points;
        if (i < 20 || i > 24)
        {
            points.push_back({ -2.0 + i * dt, 0.0, 3.0 });
        }
        robotik::Detections frame = peopleAt(i * dt, points);
        tracker.track(frame);
        if (i < 2)
        {
            EXPECT_EQ(frame.items[0].id, -1) << "not confirmed before 3 frames";
        }
        else if (!frame.items.empty())
        {
            EXPECT_EQ(frame.items[0].id, 1) << "frame " << i;
        }
        beliefs.update(frame);
    }
    ASSERT_EQ(tracker.getTracks().size(), 1U);
    EXPECT_NEAR(tracker.getTracks()[0].velocity.x.value(), 1.0, 0.1);
    ASSERT_EQ(beliefs.persons().size(), 1U);
    EXPECT_EQ(beliefs.persons()[0].name, "person_1");
}

// ----------------------------------------------------------------------------
TEST(PersonTracker, TwoPeopleWhoCrossKeepTheirIds)
{
    robotik::PersonTracker tracker;
    double const dt = 1.0 / 30.0;
    int left = 0; // id of the person who starts on the left
    int right = 0;
    for (int i = 0; i < 120; ++i)
    {
        double const x = -2.0 + i * dt * 1.2;
        robotik::Detections frame =
            peopleAt(i * dt, { { x, 0.0, 3.0 }, { -x, 0.5, 3.0 } });
        tracker.track(frame);
        if (i == 10)
        {
            left = frame.items[0].id;
            right = frame.items[1].id;
            EXPECT_NE(left, right);
        }
        if (i > 10)
        {
            EXPECT_EQ(frame.items[0].id, left) << "frame " << i;
            EXPECT_EQ(frame.items[1].id, right) << "frame " << i;
        }
    }
}

// ----------------------------------------------------------------------------
TEST(PersonTracker, AnUnsureDetectionKeepsATrackButStartsNone)
{
    robotik::PersonTracker tracker;
    for (int i = 0; i < 5; ++i)
    {
        robotik::Detections frame = peopleAt(i * 0.1, { { 0.0, 0.0, 3.0 } });
        tracker.track(frame);
    }
    // Half hidden for 2 s, longer than lost_after: the unsure boxes keep it.
    for (int i = 5; i < 25; ++i)
    {
        robotik::Detections frame =
            peopleAt(i * 0.1, { { 0.0, 0.0, 3.0 }, { 3.0, 0.0, 3.0 } }, 0.3F);
        tracker.track(frame);
        EXPECT_EQ(frame.items[0].id, 1);
        EXPECT_EQ(frame.items[1].id, -1);
    }
    EXPECT_EQ(tracker.getTracks().size(), 1U);
    // Nobody for longer than lost_after: dropped.
    robotik::Detections empty = peopleAt(4.0, {});
    tracker.track(empty);
    EXPECT_TRUE(tracker.getTracks().empty());
}

// ----------------------------------------------------------------------------
TEST(PersonTracker, TheBoxHeightGivesTheDistanceWithoutDepth)
{
    robotik::PersonTracker::Settings settings;
    settings.confirm_after = 1U;
    robotik::PersonTracker tracker(settings);
    robotik::Detections frame = peopleAt(0.0, {});
    robotik::Detection& person = frame.items.emplace_back();
    person.label = robotik::PERSON_LABEL;
    person.confidence = 0.9F;
    // fy = 171 px: a person of 1.7 m seen 171 px tall is 1.7 m away.
    frame.intrinsics = robotik::CameraIntrinsics{};
    person.center = { static_cast<float>(frame.intrinsics.cx),
                      static_cast<float>(frame.intrinsics.cy) };
    person.box = { 150, 35, 170, 205 };
    tracker.track(frame);
    ASSERT_EQ(tracker.getTracks().size(), 1U);
    EXPECT_NEAR(tracker.getTracks()[0].position.z, 1.7, 1e-6);
    EXPECT_NEAR(tracker.getTracks()[0].position.x, 0.0, 1e-6);
    EXPECT_EQ(frame.items[0].id, 1);
}

// -----------------------------------------------------------------------------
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
