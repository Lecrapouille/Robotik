// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The tracking of objects in the beliefs (Beliefs::Tracking): two cups seen
// by a camera that moves, a cup hidden, a cup out of view, a cup moved.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"

#include <cmath>
#include <numbers>
#include <vector>

using namespace robotik::literals;
using robotik::TrackState;
using robotik::Vector3;

namespace
{

//! Size of a cup (m).
Vector3 const CUP_SIZE{ 0.08, 0.08, 0.10 };
//! Where the cups really are.
Vector3 const COFFEE{ 0.2, 0.0, 0.05 };
Vector3 const ESPRESSO{ -0.2, 0.1, 0.05 };

// -----------------------------------------------------------------------------
//! A camera 1 m above the floor at (@p p_x, @p p_y), looking down.
robotik::Pose cameraAt(double p_x, double p_y)
{
    return { { p_x, p_y, 1.0 },
             robotik::Quaternion::fromAngleAxis(
                 robotik::Radians(std::numbers::pi), { 1.0, 0.0, 0.0 }) };
}

//! One thing seen: its label and where (world frame).
struct Seen
{
    char const* label;
    Vector3 point;
};

// -----------------------------------------------------------------------------
//! A frame of the camera at @p p_camera, time @p p_time, showing @p p_seen
//! with a depth (3D points) and a box of 20 px around each.
robotik::Detections frameOf(robotik::Pose const& p_camera,
                            double p_time,
                            std::vector<Seen> const& p_seen)
{
    robotik::Detections frame;
    frame.camera = p_camera;
    frame.intrinsics = robotik::CameraIntrinsics::fromFov(
        320U, 240U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
    frame.stamp = robotik::Seconds(p_time);
    for (Seen const& seen : p_seen)
    {
        robotik::Detection& detection = frame.items.emplace_back();
        detection.label = seen.label;
        detection.confidence = 0.8F;
        Vector3 const local = p_camera.inverse() * seen.point;
        detection.position = local;
        auto const pixel = frame.intrinsics.project(local);
        if (pixel)
        {
            detection.center = { float((*pixel)[0]), float((*pixel)[1]) };
            detection.box = { int((*pixel)[0]) - 20,
                              int((*pixel)[1]) - 20,
                              int((*pixel)[0]) + 20,
                              int((*pixel)[1]) + 20 };
        }
    }
    return frame;
}

// -----------------------------------------------------------------------------
//! Beliefs that track two cups declared 5 cm away from where they are.
robotik::Beliefs twoCups()
{
    robotik::Beliefs beliefs;
    beliefs.setTracking(robotik::Beliefs::Tracking{});
    beliefs.add("coffee", COFFEE + Vector3{ 0.05, 0.0, 0.0 }, CUP_SIZE);
    beliefs.add("espresso", ESPRESSO + Vector3{ 0.0, -0.05, 0.0 }, CUP_SIZE);
    return beliefs;
}

// -----------------------------------------------------------------------------
//! Shows both cups @p p_count times at 10 Hz from a camera above the
//! origin, with a noise of ±1 cm; returns the time of the last frame.
double showBoth(robotik::Beliefs& p_beliefs, int p_count, double p_from = 0.0)
{
    double time = p_from;
    for (int i = 0; i < p_count; ++i)
    {
        time += 0.1;
        Vector3 const noise{ (i % 2 == 0 ? 0.01 : -0.01), 0.0, 0.0 };
        p_beliefs.update(frameOf(cameraAt(0.0, 0.0),
                                 time,
                                 { { "coffee", COFFEE + noise },
                                   { "espresso", ESPRESSO - noise } }));
    }
    return time;
}

} // namespace

// -----------------------------------------------------------------------------
TEST(ObjectTracking, TwoCupsAreConfirmedWhereTheyAreWhileTheCameraMoves)
{
    robotik::Beliefs beliefs = twoCups();
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    robotik::WorldObject const& espresso = *beliefs.find("espresso");
    EXPECT_EQ(coffee.state, TrackState::Tentative);
    EXPECT_NEAR(coffee.position_variance, 0.09, 1e-12) << "doubt of a prior";

    for (int i = 0; i < 20; ++i)
    {
        double const time = 0.1 * (i + 1);
        Vector3 const noise{ (i % 2 == 0 ? 0.01 : -0.01), 0.005, 0.0 };
        beliefs.update(frameOf(cameraAt(-0.1 + 0.01 * i, 0.05),
                               time,
                               { { "coffee", COFFEE + noise },
                                 { "espresso", ESPRESSO - noise } }));
        if (i == 0)
        {
            EXPECT_EQ(coffee.state, TrackState::Tentative)
                << "one detection does not confirm";
        }
    }
    for (robotik::WorldObject const* cup : { &coffee, &espresso })
    {
        EXPECT_EQ(cup->state, TrackState::Confirmed) << cup->name;
        EXPECT_TRUE(cup->existence.confirmed);
        EXPECT_GT(cup->existence.confidence, 0.95);
        EXPECT_LT(cup->position_variance, 0.001) << "sure of where";
        EXPECT_NEAR(cup->position.z, 0.05, 1e-12) << "height kept";
        EXPECT_EQ(cup->observations, 20U);
        EXPECT_EQ(cup->source, robotik::BeliefSource::Sensed);
    }
    EXPECT_NEAR(coffee.position.x, COFFEE.x, 0.01);
    EXPECT_NEAR(coffee.position.y, COFFEE.y, 0.01);
    EXPECT_NEAR(espresso.position.x, ESPRESSO.x, 0.01);
    EXPECT_NEAR(espresso.position.y, ESPRESSO.y, 0.01);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, AConfirmedCupRefusesAFarDetectionButAPriorAcceptsIt)
{
    robotik::Beliefs beliefs = twoCups();
    showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    Vector3 const before = coffee.position;
    EXPECT_FALSE(beliefs.observe(
        "coffee", COFFEE + Vector3{ 0.3, 0.0, 0.0 }, 0.9F, 2.1_s));
    EXPECT_EQ(coffee.position.x, before.x);
    EXPECT_EQ(coffee.observations, 20U);

    // The prior is unsure: the same jump fits it.
    robotik::Beliefs fresh = twoCups();
    EXPECT_TRUE(fresh.observe(
        "coffee", COFFEE + Vector3{ 0.3, 0.0, 0.0 }, 0.9F, 0.1_s));
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, AHiddenCupIsOccludedThenLostThenFoundAgain)
{
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    robotik::WorldObject const& espresso = *beliefs.find("espresso");
    Vector3 const kept = coffee.position;
    robotik::Seconds const last_seen = coffee.seen;

    // In view, not detected: one miss leaves it confirmed.
    time += 0.1;
    beliefs.update(
        frameOf(cameraAt(0.0, 0.0), time, { { "espresso", ESPRESSO } }));
    EXPECT_EQ(coffee.state, TrackState::Occluded);
    EXPECT_TRUE(coffee.existence.confirmed);
    EXPECT_EQ(espresso.state, TrackState::Confirmed);
    int misses = 1;
    while (coffee.state != TrackState::Lost && misses < 50)
    {
        time += 0.1;
        beliefs.update(
            frameOf(cameraAt(0.0, 0.0), time, { { "espresso", ESPRESSO } }));
        ++misses;
    }
    EXPECT_EQ(coffee.state, TrackState::Lost);
    EXPECT_GE(misses, 4);
    EXPECT_LE(misses, 8);
    EXPECT_EQ(coffee.position.x, kept.x) << "the memory keeps the place";
    EXPECT_EQ(coffee.seen, last_seen) << "a miss is not a sighting";
    EXPECT_NE(beliefs.find("coffee"), nullptr) << "never removed";
    EXPECT_GT(coffee.position_variance, 0.0);

    // Someone moved it 40 cm: far outside the gate, but it was lost.
    Vector3 const moved = COFFEE + Vector3{ -0.1, -0.4, 0.0 };
    for (int i = 0; i < 10; ++i)
    {
        time += 0.1;
        beliefs.update(
            frameOf(cameraAt(0.0, 0.0),
                    time,
                    { { "coffee", moved }, { "espresso", ESPRESSO } }));
    }
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_NEAR(coffee.position.x, moved.x, 1e-6);
    EXPECT_NEAR(coffee.position.y, moved.y, 1e-6);
    EXPECT_NEAR(coffee.position.z, 0.05, 1e-12);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, AbsenceIsNoEvidenceWhenTheCupCannotBeSeen)
{
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    double const sure = coffee.existence.confidence;

    // The camera looks 2 m away: neither cup is in the picture.
    for (int i = 0; i < 30; ++i)
    {
        time += 0.1;
        beliefs.update(frameOf(cameraAt(2.0, 0.0), time, {}));
    }
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_EQ(coffee.existence.confidence, sure);

    // A person stands in front of the cup, half way on the line from the
    // camera: its box covers the cup.
    Vector3 const between = (COFFEE + cameraAt(0.0, 0.0).position) * 0.5;
    for (int i = 0; i < 30; ++i)
    {
        time += 0.1;
        beliefs.update(
            frameOf(cameraAt(0.0, 0.0),
                    time,
                    { { "person", between }, { "espresso", ESPRESSO } }));
    }
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_EQ(coffee.existence.confidence, sure);

    // Too far for the detector: 4 m (Tracking::range is 3 m).
    robotik::Pose far = cameraAt(0.2, 0.0);
    far.position.z = 4.05;
    for (int i = 0; i < 30; ++i)
    {
        time += 0.1;
        beliefs.update(frameOf(far, time, {}));
    }
    EXPECT_EQ(coffee.existence.confidence, sure);

    // While not seen, the doubt grows, never above the doubt of a prior.
    EXPECT_GT(coffee.position_variance, 0.0001);
    EXPECT_LE(coffee.position_variance, 0.09);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, ACarriedCupIsConfirmedAndNotMissed)
{
    robotik::Beliefs beliefs = twoCups();
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    beliefs.place(
        "coffee", { 0.0, 0.0, 0.05 }, 1.0_s, robotik::BeliefSource::Carried);
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_TRUE(coffee.existence.confirmed);
    for (int i = 0; i < 20; ++i)
    {
        beliefs.update(frameOf(cameraAt(0.0, 0.0), 1.0 + 0.1 * (i + 1), {}));
    }
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_EQ(coffee.existence.confidence, 1.0);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, WithoutTrackingTheBeliefsAreAsBefore)
{
    robotik::Beliefs beliefs;
    beliefs.setGate(0.1_m);
    beliefs.add("coffee", COFFEE, CUP_SIZE);
    showBoth(beliefs, 5);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    EXPECT_EQ(coffee.observations, 5U);
    EXPECT_EQ(coffee.state, TrackState::Tentative);
    EXPECT_EQ(coffee.existence.confidence, 0.0);
    EXPECT_EQ(coffee.position_variance, 0.0);
    EXPECT_FALSE(beliefs.getTracking());
}
