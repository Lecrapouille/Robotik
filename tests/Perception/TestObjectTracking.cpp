// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The tracking of objects in the beliefs (Beliefs::Tracking): two cups seen
// by a camera that moves, a cup hidden, a cup out of view, a cup moved.

#include "main.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"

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
        640U, 480U, robotik::Radians(70.0 * std::numbers::pi / 180.0));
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
    beliefs.add("coffee", COFFEE + Vector3{ 0.05, 0.0, 0.0 }, CUP_SIZE, "cup");
    beliefs.add(
        "espresso", ESPRESSO + Vector3{ 0.0, -0.05, 0.0 }, CUP_SIZE, "cup");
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

// -----------------------------------------------------------------------------
//! Shows only the coffee @p p_count times at 10 Hz, with the label
//! @p p_label, at @p p_point; returns the time of the last frame.
double showCoffee(robotik::Beliefs& p_beliefs,
                  char const* p_label,
                  Vector3 const& p_point,
                  int p_count,
                  double p_from)
{
    double time = p_from;
    for (int i = 0; i < p_count; ++i)
    {
        time += 0.1;
        p_beliefs.update(
            frameOf(cameraAt(0.0, 0.0),
                    time,
                    { { p_label, p_point }, { "espresso", ESPRESSO } }));
    }
    return time;
}

// -----------------------------------------------------------------------------
//! The answer of the belief query @p p_name about @p p_object.
std::optional<double> ask(robotik::Beliefs& p_beliefs,
                          double p_time,
                          char const* p_name,
                          char const* p_object)
{
    robotik::CellContext context{ p_beliefs };
    context.time = robotik::Seconds(p_time);
    for (robotik::ConditionQuery const& query :
         robotik::beliefVocabulary(context).queries)
    {
        if (query.name == p_name)
        {
            return query.answer({ p_object });
        }
    }
    ADD_FAILURE() << "no query " << p_name;
    return std::nullopt;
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
TEST(ObjectTracking, APriorNeverSeenTakesTheFirstDetectionOfItsName)
{
    // The scenario says the coffee is 1.5 m away from where it is: a hint,
    // not a sighting. The first detection named coffee wins, far outside
    // the gate, and it is not counted as a reacquisition.
    robotik::Beliefs beliefs;
    beliefs.setTracking(robotik::Beliefs::Tracking{});
    beliefs.add("coffee", COFFEE + Vector3{ 1.5, 0.0, 0.0 }, CUP_SIZE, "cup");
    beliefs.update(frameOf(cameraAt(0.0, 0.0), 0.1, { { "coffee", COFFEE } }));
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    EXPECT_EQ(coffee.observations, 1U);
    EXPECT_NEAR(coffee.position.x, COFFEE.x, 1e-6);
    EXPECT_EQ(beliefs.getCounts().reacquisitions, 0U);
    EXPECT_EQ(beliefs.getCounts().refused, 0U);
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

    // Too small for the detector: the cup would look 29 px wide.
    robotik::Beliefs::Tracking fussy;
    fussy.smallest_size = 40.0;
    robotik::Beliefs small;
    small.setTracking(fussy);
    small.add("coffee", COFFEE, CUP_SIZE, "cup");
    double t = showBoth(small, 20);
    double const before = small.find("coffee")->existence.confidence;
    for (int i = 0; i < 30; ++i)
    {
        t += 0.1;
        small.update(frameOf(cameraAt(0.0, 0.0), t, {}));
    }
    EXPECT_EQ(small.find("coffee")->existence.confidence, before);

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

// -----------------------------------------------------------------------------
TEST(ObjectTracking, TwoCupsOfOneClassKeepTheirNames)
{
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    robotik::WorldObject const& espresso = *beliefs.find("espresso");
    EXPECT_EQ(coffee.kind, "cup");

    // The colours are not seen any more: the detector says "cup" only.
    for (int i = 0; i < 20; ++i)
    {
        time += 0.1;
        Vector3 const noise{ (i % 2 == 0 ? 0.01 : -0.01), 0.005, 0.0 };
        beliefs.update(frameOf(
            cameraAt(0.0, 0.0),
            time,
            { { "cup", ESPRESSO + noise }, { "cup", COFFEE - noise } }));
    }
    for (robotik::WorldObject const* cup : { &coffee, &espresso })
    {
        EXPECT_EQ(cup->state, TrackState::Confirmed) << cup->name;
        EXPECT_EQ(cup->observations, 40U) << cup->name;
    }
    EXPECT_NEAR(coffee.position.x, COFFEE.x, 0.01);
    EXPECT_NEAR(espresso.position.x, ESPRESSO.x, 0.01);

    // A cup far from both: it is no known cup, nothing moves.
    time += 0.1;
    beliefs.update(frameOf(cameraAt(0.0, 0.0),
                           time,
                           { { "cup", { 0.0, -0.3, 0.05 } },
                             { "coffee", COFFEE },
                             { "espresso", ESPRESSO } }));
    EXPECT_NEAR(coffee.position.x, COFFEE.x, 0.01);
    EXPECT_EQ(coffee.observations, 41U);
    EXPECT_EQ(espresso.observations, 41U);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, ACupMovedInViewIsLostThenFoundAgain)
{
    // The gate refuses the cup at its new place; the misses at the old
    // place lose it; the next detection finds it: no cup stays lost
    // because of the gate.
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    Vector3 const moved = COFFEE + Vector3{ -0.1, -0.35, 0.0 };
    time = showCoffee(beliefs, "coffee", moved, 15, time);
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_NEAR(coffee.position.x, moved.x, 0.01);
    EXPECT_NEAR(coffee.position.y, moved.y, 0.01);
    robotik::Beliefs::Counts const& counts = beliefs.getCounts();
    EXPECT_GE(counts.refused, 4U);
    EXPECT_LE(counts.refused, 8U);
    EXPECT_EQ(counts.losses, 1U);
    EXPECT_EQ(counts.reacquisitions, 1U);

    beliefs.clear();
    EXPECT_EQ(beliefs.getCounts().losses, 0U);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, ALostCupIsNotFoundByItsClassAlone)
{
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    Vector3 const moved = COFFEE + Vector3{ -0.1, -0.35, 0.0 };
    time = showCoffee(beliefs, "cup", moved, 15, time);
    EXPECT_EQ(coffee.state, TrackState::Lost)
        << "a cup without its name could be any cup";
    EXPECT_NEAR(coffee.position.x, COFFEE.x, 0.02);
    EXPECT_EQ(beliefs.getCounts().reacquisitions, 0U);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, ACupFoundOnAnotherTableTakesItsHeight)
{
    robotik::Beliefs beliefs = twoCups();
    double time = showBoth(beliefs, 20);
    robotik::WorldObject const& coffee = *beliefs.find("coffee");
    // Lost, then seen on a table 0.75 m high.
    for (int i = 0; i < 10; ++i)
    {
        time += 0.1;
        beliefs.update(
            frameOf(cameraAt(0.0, 0.0), time, { { "espresso", ESPRESSO } }));
    }
    ASSERT_EQ(coffee.state, TrackState::Lost);
    Vector3 const on_table{ 0.1, -0.2, 0.80 };
    showCoffee(beliefs, "coffee", on_table, 10, time);
    EXPECT_EQ(coffee.state, TrackState::Confirmed);
    EXPECT_NEAR(coffee.position.z, 0.80, 1e-9);
    EXPECT_NEAR(coffee.position.x, on_table.x, 1e-6);
}

// -----------------------------------------------------------------------------
TEST(ObjectTracking, TheQueriesSayWhatTheRobotKnows)
{
    robotik::Beliefs beliefs = twoCups();
    EXPECT_EQ(ask(beliefs, 0.0, "visible", "coffee"), 0.0);
    EXPECT_EQ(ask(beliefs, 0.0, "located", "coffee"), 0.0) << "a prior";
    EXPECT_EQ(ask(beliefs, 0.0, "confirmed", "coffee"), 0.0);
    EXPECT_FALSE(ask(beliefs, 0.0, "visible", "teapot")) << "unknown";

    double time = showBoth(beliefs, 20);
    EXPECT_EQ(ask(beliefs, time, "visible", "coffee"), 1.0);
    EXPECT_EQ(ask(beliefs, time, "located", "coffee"), 1.0);
    EXPECT_EQ(ask(beliefs, time, "confirmed", "coffee"), 1.0);

    // The camera looks away for a minute: no longer visible, still
    // located (the doubt grows slowly), still confirmed (no evidence).
    for (int i = 0; i < 600; ++i)
    {
        time += 0.1;
        beliefs.update(frameOf(cameraAt(5.0, 0.0), time, {}));
    }
    EXPECT_EQ(ask(beliefs, time, "visible", "coffee"), 0.0);
    EXPECT_EQ(ask(beliefs, time, "confirmed", "coffee"), 1.0);
    EXPECT_EQ(ask(beliefs, time, "located", "coffee"), 0.0)
        << "after 60 s the doubt is larger than 15 cm";

    // Without tracking: confirmed has no answer.
    robotik::Beliefs plain;
    plain.add("coffee", COFFEE, CUP_SIZE, "cup");
    EXPECT_FALSE(ask(plain, 0.0, "confirmed", "coffee"));
    EXPECT_EQ(ask(plain, 0.0, "located", "coffee"), 0.0);
}
