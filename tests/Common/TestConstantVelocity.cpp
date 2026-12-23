// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Estimation/ConstantVelocity.hpp"

#include <cmath>
#include <limits>
#include <random>

using namespace robotik::literals;
using robotik::ConstantVelocityAxis;

namespace
{
constexpr double EPS = 1e-12;

// -----------------------------------------------------------------------------
//! @return true when two axes hold the same numbers.
bool same(ConstantVelocityAxis const& p_a, ConstantVelocityAxis const& p_b)
{
    return p_a.position == p_b.position && p_a.velocity == p_b.velocity &&
           p_a.position_variance == p_b.position_variance &&
           p_a.covariance == p_b.covariance &&
           p_a.velocity_variance == p_b.velocity_variance;
}

// -----------------------------------------------------------------------------
//! @return true when the covariance of the axis is a covariance: symmetric
//! by construction, positive diagonal and positive determinant.
bool isCovariance(ConstantVelocityAxis const& p_axis)
{
    return p_axis.position_variance > 0.0 && p_axis.velocity_variance > 0.0 &&
           p_axis.position_variance * p_axis.velocity_variance -
                   p_axis.covariance * p_axis.covariance >=
               -EPS;
}
} // namespace

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, APredictionWithoutNoiseFollowsTheMatrixOfMotion)
{
    // P = F P Fᵀ with F = [1 dt; 0 1] and P = I gives [1+dt² dt; dt 1].
    ConstantVelocityAxis axis =
        robotik::makeConstantVelocityAxis(1.0, 1.0, 1.0);
    axis.velocity = 2.0;
    ASSERT_TRUE(robotik::predict(axis, 0.5_s, 0.0));
    EXPECT_NEAR(axis.position, 2.0, EPS);
    EXPECT_NEAR(axis.position_variance, 1.25, EPS);
    EXPECT_NEAR(axis.covariance, 0.5, EPS);
    EXPECT_NEAR(axis.velocity_variance, 1.0, EPS);
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, TheNoiseOfAccelerationGrowsTheDoubt)
{
    ConstantVelocityAxis axis =
        robotik::makeConstantVelocityAxis(0.0, 0.0, 0.0);
    ASSERT_TRUE(robotik::predict(axis, 2.0_s, 3.0));
    // Q = q [dt³/3 dt²/2; dt²/2 dt].
    EXPECT_NEAR(axis.position_variance, 3.0 * 8.0 / 3.0, EPS);
    EXPECT_NEAR(axis.covariance, 3.0 * 4.0 / 2.0, EPS);
    EXPECT_NEAR(axis.velocity_variance, 3.0 * 2.0, EPS);
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, AMeasureMovesTheEstimateByTheRatioOfTheDoubts)
{
    // Same doubt on both sides: the estimate goes half way, the doubt halves.
    ConstantVelocityAxis axis =
        robotik::makeConstantVelocityAxis(0.0, 0.04, 1.0);
    ASSERT_TRUE(robotik::correct(axis, 1.0, 0.04));
    EXPECT_NEAR(axis.position, 0.5, EPS);
    EXPECT_NEAR(axis.position_variance, 0.02, EPS);
    EXPECT_NEAR(axis.velocity, 0.0, EPS); // no covariance: the speed stays
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, NoisyMeasuresOfAMovingThingGiveItsSpeed)
{
    std::mt19937 random(7U);
    std::normal_distribution<double> noise(0.0, 0.05);
    ConstantVelocityAxis axis =
        robotik::makeConstantVelocityAxis(0.0, 0.0025, 4.0);
    double const speed = 0.8;
    double const dt = 1.0 / 30.0;
    for (int i = 1; i <= 300; ++i)
    {
        ASSERT_TRUE(robotik::predict(axis, robotik::Seconds(dt), 0.01));
        ASSERT_TRUE(
            robotik::correct(axis, speed * dt * i + noise(random), 0.0025));
        ASSERT_TRUE(isCovariance(axis)) << "step " << i;
    }
    EXPECT_NEAR(axis.position, speed * dt * 300, 0.05);
    EXPECT_NEAR(axis.velocity, speed, 0.1);
    EXPECT_LT(axis.position_variance, 0.0025);
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, AnInvalidInputLeavesTheAxisUnchanged)
{
    double const nan = std::numeric_limits<double>::quiet_NaN();
    double const inf = std::numeric_limits<double>::infinity();
    ConstantVelocityAxis axis =
        robotik::makeConstantVelocityAxis(1.0, 0.1, 0.2);
    axis.velocity = 0.3;
    ConstantVelocityAxis const before = axis;

    EXPECT_FALSE(robotik::predict(axis, 0.0_s, 1.0));  // no time
    EXPECT_FALSE(robotik::predict(axis, -0.1_s, 1.0)); // time back
    EXPECT_FALSE(robotik::predict(axis, robotik::Seconds(nan), 1.0));
    EXPECT_FALSE(robotik::predict(axis, 0.1_s, -1.0)); // negative noise
    EXPECT_FALSE(robotik::predict(axis, 0.1_s, inf));
    EXPECT_FALSE(robotik::correct(axis, nan, 0.01)); // no measure
    EXPECT_FALSE(robotik::correct(axis, 1.0, 0.0));  // a perfect sensor
    EXPECT_FALSE(robotik::correct(axis, 1.0, -0.01));
    EXPECT_FALSE(robotik::correct(axis, 1.0, nan));
    EXPECT_TRUE(same(axis, before));
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, TheMahalanobisDistanceWeighsTheInnovationByTheDoubt)
{
    ConstantVelocityAxis const axis =
        robotik::makeConstantVelocityAxis(1.0, 0.03, 1.0);
    // (1.2 - 1)² / (0.03 + 0.01) = 1.
    EXPECT_NEAR(robotik::mahalanobis(axis, 1.2, 0.01), 1.0, EPS);
    EXPECT_NEAR(robotik::mahalanobis(axis, 0.8, 0.01), 1.0, EPS);
    EXPECT_EQ(robotik::mahalanobis(axis, 1.0, 0.01), 0.0);
    // The same jump passes when the estimate is unsure, not when it is sure.
    ConstantVelocityAxis unsure = axis;
    unsure.position_variance = 1.0;
    EXPECT_LT(robotik::mahalanobis(unsure, 1.5, 0.01), robotik::CHI2_95_2D);
    EXPECT_GT(robotik::mahalanobis(axis, 1.5, 0.01), robotik::CHI2_95_2D);
}

// -----------------------------------------------------------------------------
TEST(ConstantVelocity, AnInvalidMeasureIsInfinitelyFar)
{
    double const nan = std::numeric_limits<double>::quiet_NaN();
    double const inf = std::numeric_limits<double>::infinity();
    ConstantVelocityAxis const axis =
        robotik::makeConstantVelocityAxis(1.0, 0.03, 1.0);
    EXPECT_EQ(robotik::mahalanobis(axis, nan, 0.01), inf);
    EXPECT_EQ(robotik::mahalanobis(axis, inf, 0.01), inf);
    EXPECT_EQ(robotik::mahalanobis(axis, 1.0, 0.0), inf);
    EXPECT_EQ(robotik::mahalanobis(axis, 1.0, -1.0), inf);
}
