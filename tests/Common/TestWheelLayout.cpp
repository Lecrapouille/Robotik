// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Mobility/WheelLayout.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

using namespace robotik::literals;
using robotik::AngularVelocity;
using robotik::PlanarVelocity;
using robotik::WheelLayout;

namespace
{
constexpr double EPS = 1e-12;
constexpr double SIN60 = std::numbers::sqrt3 / 2.0;

// -----------------------------------------------------------------------------
//! Wheel speeds of a velocity, as plain numbers.
std::vector<double> speedsOf(WheelLayout const& p_layout,
                             PlanarVelocity const& p_velocity)
{
    std::vector<AngularVelocity> speeds(p_layout.countWheels());
    p_layout.toWheelSpeeds(p_velocity, speeds);
    std::vector<double> out;
    for (AngularVelocity const speed : speeds)
    {
        out.push_back(speed.value());
    }
    return out;
}

// -----------------------------------------------------------------------------
//! Velocity of the base for wheel speeds given as plain numbers.
PlanarVelocity velocityOf(WheelLayout const& p_layout,
                          std::vector<double> const& p_speeds)
{
    std::vector<AngularVelocity> speeds;
    for (double const speed : p_speeds)
    {
        speeds.emplace_back(speed);
    }
    return p_layout.toBaseVelocity(speeds);
}

// -----------------------------------------------------------------------------
//! Expects two velocities to be equal up to rounding.
void expectVelocity(PlanarVelocity const& p_actual,
                    double p_forward,
                    double p_lateral,
                    double p_yaw,
                    double p_eps = EPS)
{
    EXPECT_NEAR(p_actual.forward.value(), p_forward, p_eps);
    EXPECT_NEAR(p_actual.lateral.value(), p_lateral, p_eps);
    EXPECT_NEAR(p_actual.yaw.value(), p_yaw, p_eps);
}

// -----------------------------------------------------------------------------
//! Expects wheel speeds equal to @p p_expected up to rounding.
void expectSpeeds(std::vector<double> const& p_actual,
                  std::vector<double> const& p_expected)
{
    ASSERT_EQ(p_actual.size(), p_expected.size());
    for (std::size_t i = 0; i < p_actual.size(); ++i)
    {
        EXPECT_NEAR(p_actual[i], p_expected[i], EPS) << "wheel " << i;
    }
}
} // namespace

// -----------------------------------------------------------------------------
//! The factory gives the table that the grid demo used (MECANUM in Grid.cpp
//! before the move): 1, -/+1, -/+0.47 per wheel, radius 0.1 m.
TEST(WheelLayout, MecanumGivesTheTableOfTheGridDemo)
{
    auto const layout =
        robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
    ASSERT_EQ(layout.countWheels(), 4u);
    EXPECT_TRUE(layout.isHolonomic());
    expectSpeeds(speedsOf(layout, { 1.0_mps, 0.0_mps, 0.0_rad_per_s }),
                 { 10.0, 10.0, 10.0, 10.0 });
    expectSpeeds(speedsOf(layout, { 0.0_mps, 1.0_mps, 0.0_rad_per_s }),
                 { -10.0, 10.0, 10.0, -10.0 });
    expectSpeeds(speedsOf(layout, { 0.0_mps, 0.0_mps, 1.0_rad_per_s }),
                 { -4.7, 4.7, -4.7, 4.7 });
}

// -----------------------------------------------------------------------------
//! The factory gives the table that the grid demo used (KIWI in Grid.cpp).
TEST(WheelLayout, KiwiGivesTheTableOfTheGridDemo)
{
    auto const layout = robotik::require(WheelLayout::kiwi(0.1_m, 0.30_m));
    ASSERT_EQ(layout.countWheels(), 3u);
    EXPECT_TRUE(layout.isHolonomic());
    expectSpeeds(speedsOf(layout, { 1.0_mps, 0.0_mps, 0.0_rad_per_s }),
                 { 0.0, -10.0 * SIN60, 10.0 * SIN60 });
    expectSpeeds(speedsOf(layout, { 0.0_mps, 1.0_mps, 0.0_rad_per_s }),
                 { 10.0, -5.0, -5.0 });
    expectSpeeds(speedsOf(layout, { 0.0_mps, 0.0_mps, 1.0_rad_per_s }),
                 { 3.0, 3.0, 3.0 });
}

// -----------------------------------------------------------------------------
//! Translation, rotation and both together come back unchanged through the
//! wheels on the holonomic layouts.
TEST(WheelLayout, HolonomicVelocitiesComeBackFromTheWheels)
{
    std::array<WheelLayout, 2> const layouts = {
        robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m)),
        robotik::require(WheelLayout::kiwi(0.1_m, 0.30_m))
    };
    std::array<PlanarVelocity, 5> const velocities = {
        PlanarVelocity{ 0.5_mps, 0.0_mps, 0.0_rad_per_s },
        PlanarVelocity{ 0.0_mps, -0.3_mps, 0.0_rad_per_s },
        PlanarVelocity{ 0.0_mps, 0.0_mps, 1.2_rad_per_s },
        PlanarVelocity{ 0.4_mps, 0.2_mps, -0.7_rad_per_s },
        PlanarVelocity{ -1e-4_mps, 2e-4_mps, 1e-4_rad_per_s }
    };
    for (WheelLayout const& layout : layouts)
    {
        for (PlanarVelocity const& v : velocities)
        {
            expectVelocity(velocityOf(layout, speedsOf(layout, v)),
                           v.forward.value(),
                           v.lateral.value(),
                           v.yaw.value());
        }
    }
}

// -----------------------------------------------------------------------------
//! A differential drive with its axle behind the origin: turning in place
//! about the axle moves the origin sideways, and a pure side speed is out of
//! reach (zero wheel speeds, zero motion).
TEST(WheelLayout, DifferentialCannotMoveSideways)
{
    auto const layout =
        robotik::require(WheelLayout::differential(0.1_m, 0.3_m, -0.15_m));
    EXPECT_FALSE(layout.isHolonomic());

    // Same speed on both wheels: straight ahead at r × speed.
    expectVelocity(velocityOf(layout, { 4.0, 4.0 }), 0.4, 0.0, 0.0);
    // Opposite speeds: the axle turns in place, yaw = 2 r w / track; the
    // origin, 0.15 m ahead of the axle, moves at yaw × 0.15 to the left.
    double const yaw = 2.0 * 0.1 * 3.0 / 0.3;
    expectVelocity(velocityOf(layout, { -3.0, 3.0 }), 0.0, 0.15 * yaw, yaw);

    // A velocity that the drive can make comes back unchanged.
    PlanarVelocity const turn{ 0.3_mps, 0.15_mps, 1.0_rad_per_s };
    expectVelocity(velocityOf(layout, speedsOf(layout, turn)), 0.3, 0.15, 1.0);

    // Sideways only: the wheels do not turn, so the base does not move.
    PlanarVelocity const side{ 0.0_mps, 0.3_mps, 0.0_rad_per_s };
    expectSpeeds(speedsOf(layout, side), { 0.0, 0.0 });
}

// -----------------------------------------------------------------------------
//! The equations of the line follower (DriveGeometry in DiffDrive.cpp): its
//! wheel axes point to -Y, so a positive joint speed drives backwards.
TEST(WheelLayout, DifferentialWithReversedAxesGivesTheLineFollowerTwist)
{
    double const r = 0.1;
    double const track = 0.3;
    WheelLayout::Wheel const wheels[2] = {
        { -0.15_m, 0.15_m, -1.0, 0.0, 0.1_m, WheelLayout::Wheel::Kind::Fixed },
        { -0.15_m, -0.15_m, -1.0, 0.0, 0.1_m, WheelLayout::Wheel::Kind::Fixed }
    };
    auto const layout = robotik::require(WheelLayout::create(wheels));
    double const left = 2.0;
    double const right = 5.0;
    // DriveGeometry::twist: speed = sign r (l + r) / 2,
    // yaw = sign r (right - left) / track, with sign = -1.
    double const speed = -r * (left + right) / 2.0;
    double const yaw = -r * (right - left) / track;
    expectVelocity(velocityOf(layout, { left, right }), speed, 0.15 * yaw, yaw);
}

// -----------------------------------------------------------------------------
//! The motion depends on the wheels: no speed, no motion; a blocked or a
//! slow wheel makes the base drift in the direction that this wheel no
//! longer pushes (moved from P0 of the mobility roadmap).
TEST(WheelLayout, WheelSpeedsDecideTheMotionOfTheBase)
{
    auto const layout =
        robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
    expectVelocity(velocityOf(layout, { 0.0, 0.0, 0.0, 0.0 }), 0.0, 0.0, 0.0);

    // Forward at 1 m/s, front left wheel blocked: rim speeds 0, 1, 1, 1.
    // Least squares: forward = mean, lateral = signed mean, yaw = 0.47 /
    // (4 × 0.47²).
    double const yaw = 0.47 / (4.0 * 0.47 * 0.47);
    expectVelocity(
        velocityOf(layout, { 0.0, 10.0, 10.0, 10.0 }), 0.75, 0.25, yaw);
    // Half speed on the same wheel: half the drift.
    expectVelocity(
        velocityOf(layout, { 5.0, 10.0, 10.0, 10.0 }), 0.875, 0.125, yaw / 2.0);
}

// -----------------------------------------------------------------------------
//! Weights choose which wheels to trust: equal weights give the plain least
//! squares, and a wheel of tiny weight barely moves the answer.
TEST(WheelLayout, WeightsTellWhichWheelsToTrust)
{
    auto const layout =
        robotik::require(WheelLayout::mecanum(0.1_m, 0.22_m, 0.25_m));
    std::vector<AngularVelocity> const speeds = { AngularVelocity(0.0),
                                                  AngularVelocity(10.0),
                                                  AngularVelocity(10.0),
                                                  AngularVelocity(10.0) };

    std::array<double, 4> const equal = { 2.0, 2.0, 2.0, 2.0 };
    PlanarVelocity const plain = layout.toBaseVelocity(speeds);
    PlanarVelocity const weighted = layout.toBaseVelocity(speeds, equal);
    expectVelocity(weighted,
                   plain.forward.value(),
                   plain.lateral.value(),
                   plain.yaw.value());

    // The blocked front left wheel is not trusted: the three others say
    // forward at 1 m/s.
    std::array<double, 4> const free = { 1e-4, 1.0, 1.0, 1.0 };
    PlanarVelocity const v = layout.toBaseVelocity(speeds, free);
    EXPECT_NEAR(v.forward.value(), 1.0, 1e-3);
    EXPECT_NEAR(v.lateral.value(), 0.0, 1e-3);
    EXPECT_NEAR(v.yaw.value(), 0.0, 1e-3);

    // A weight of zero is kept defined.
    std::array<double, 4> const zero = { 0.0, 0.0, 0.0, 0.0 };
    expectVelocity(layout.toBaseVelocity(speeds, zero),
                   plain.forward.value(),
                   plain.lateral.value(),
                   plain.yaw.value());
    std::array<double, 3> const short_weights = { 1.0, 1.0, 1.0 };
    EXPECT_THROW((void)layout.toBaseVelocity(speeds, short_weights),
                 std::invalid_argument);
}

// -----------------------------------------------------------------------------
//! A table that cannot give the velocity of the base is refused at load.
TEST(WheelLayout, RefusesATableThatCannotGiveTheVelocity)
{
    using Wheel = WheelLayout::Wheel;
    EXPECT_FALSE(WheelLayout::create({}));

    std::array<Wheel, WheelLayout::MAX_WHEELS + 1> many{};
    for (std::size_t i = 0; i < many.size(); ++i)
    {
        many[i].x = robotik::Length(static_cast<double>(i));
    }
    EXPECT_FALSE(WheelLayout::create(many));

    Wheel const flat[3] = { { 0.3_m, 0.0_m, 0.0, 1.0, 0.0_m },
                            { -0.15_m, 0.26_m, -SIN60, -0.5, 0.1_m },
                            { -0.15_m, -0.26_m, SIN60, -0.5, 0.1_m } };
    auto const zero_radius = WheelLayout::create(flat);
    ASSERT_FALSE(zero_radius);
    EXPECT_THAT(zero_radius.error(), HasSubstr("radius"));

    Wheel const nowhere[3] = { { 0.3_m, 0.0_m, 0.0, 0.0, 0.1_m },
                               { -0.15_m, 0.26_m, -SIN60, -0.5, 0.1_m },
                               { -0.15_m, -0.26_m, SIN60, -0.5, 0.1_m } };
    EXPECT_FALSE(WheelLayout::create(nowhere));

    // Two omni wheels: three unknowns, two equations.
    Wheel const two_omni[2] = { { 0.0_m, 0.2_m, 1.0, 0.0, 0.1_m },
                                { 0.0_m, -0.2_m, 1.0, 0.0, 0.1_m } };
    auto const short_of_one = WheelLayout::create(two_omni);
    ASSERT_FALSE(short_of_one);
    EXPECT_THAT(short_of_one.error(), HasSubstr("velocity of the base"));

    // Three omni wheels pushing along the same line.
    Wheel const in_line[3] = { { 0.0_m, 0.0_m, 1.0, 0.0, 0.1_m },
                               { 0.5_m, 0.0_m, 1.0, 0.0, 0.1_m },
                               { 1.0_m, 0.0_m, 1.0, 0.0, 0.1_m } };
    EXPECT_FALSE(WheelLayout::create(in_line));

    EXPECT_FALSE(WheelLayout::differential(0.1_m, 0.0_m));
}

// -----------------------------------------------------------------------------
//! A span of the wrong size is a mistake in the code.
TEST(WheelLayout, WrongNumberOfSpeedsThrows)
{
    auto const layout = robotik::require(WheelLayout::kiwi(0.1_m, 0.3_m));
    std::array<AngularVelocity, 4> four{};
    EXPECT_THROW(layout.toWheelSpeeds({}, four), std::invalid_argument);
    EXPECT_THROW((void)layout.toBaseVelocity(four), std::invalid_argument);
    EXPECT_THROW((void)layout.getWheel(3), std::out_of_range);
}

// -----------------------------------------------------------------------------
//! Too fast wheels are slowed together, so the ratios between them stay.
TEST(WheelLayout, LimitScalesAllTheWheelsTogether)
{
    std::array<AngularVelocity, 3> speeds = { 2.0_rad_per_s,
                                              -4.0_rad_per_s,
                                              1.0_rad_per_s };
    EXPECT_DOUBLE_EQ(robotik::limitWheelSpeeds(speeds, 2.0_rad_per_s), 0.5);
    EXPECT_DOUBLE_EQ(speeds[0].value(), 1.0);
    EXPECT_DOUBLE_EQ(speeds[1].value(), -2.0);
    EXPECT_DOUBLE_EQ(speeds[2].value(), 0.5);
    EXPECT_DOUBLE_EQ(robotik::limitWheelSpeeds(speeds, 3.0_rad_per_s), 1.0);
    EXPECT_DOUBLE_EQ(speeds[1].value(), -2.0);
}

// -----------------------------------------------------------------------------
//! The arc is exact: one step of a full circle, or a thousand small steps,
//! end at the same pose. A side speed is turned into world axes.
TEST(WheelLayout, IntegrateFollowsAnExactArc)
{
    robotik::Pose start;
    start.position = { 1.0, 2.0, 0.1 };
    start.rotation = robotik::Quaternion::fromAngleAxis(
        robotik::Radians(std::numbers::pi / 2.0), { 0.0, 0.0, 1.0 });

    // Heading +Y, 1 m/s forward for 2 s: 2 m along +Y; height kept.
    robotik::Pose const ahead =
        robotik::integrate(start, { 1.0_mps, 0.0_mps, 0.0_rad_per_s }, 2.0_s);
    EXPECT_NEAR(ahead.position.x, 1.0, EPS);
    EXPECT_NEAR(ahead.position.y, 4.0, EPS);
    EXPECT_NEAR(ahead.position.z, 0.1, EPS);

    // Heading +Y, 1 m/s to the left of the base: towards -X.
    robotik::Pose const left =
        robotik::integrate(start, { 0.0_mps, 1.0_mps, 0.0_rad_per_s }, 1.0_s);
    EXPECT_NEAR(left.position.x, 0.0, EPS);
    EXPECT_NEAR(left.position.y, 2.0, EPS);

    // A full circle of radius 0.5 m in one step comes back to the start.
    PlanarVelocity const circle{ 0.5_mps, 0.2_mps, 1.0_rad_per_s };
    robotik::Pose const round = robotik::integrate(
        start, circle, robotik::Seconds(2.0 * std::numbers::pi));
    EXPECT_NEAR(round.position.x, 1.0, 1e-9);
    EXPECT_NEAR(round.position.y, 2.0, 1e-9);

    // A quarter of it, in one step or in a thousand.
    robotik::Seconds const quarter(std::numbers::pi / 2.0);
    robotik::Pose const once = robotik::integrate(start, circle, quarter);
    robotik::Pose steps = start;
    for (int i = 0; i < 1000; ++i)
    {
        steps = robotik::integrate(steps, circle, quarter / 1000.0);
    }
    EXPECT_NEAR(steps.position.x, once.position.x, 1e-9);
    EXPECT_NEAR(steps.position.y, once.position.y, 1e-9);
    // Compare headings by their cosine and sine: pi and -pi are one heading.
    double const a = robotik::yaw(steps.rotation).value();
    double const b = robotik::yaw(once.rotation).value();
    EXPECT_NEAR(std::cos(a), std::cos(b), 1e-9);
    EXPECT_NEAR(std::sin(a), std::sin(b), 1e-9);
    EXPECT_NEAR(std::cos(b), -1.0, 1e-9);
}
