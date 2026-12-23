// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Estimation/Existence.hpp"

#include <cmath>
#include <limits>

using namespace robotik::literals;
using robotik::Existence;
using robotik::ExistenceRule;

namespace
{

// -----------------------------------------------------------------------------
//! Gives @p p_count pieces of evidence @p p_evidence at 10 Hz after
//! @p p_from; returns the time of the last one.
double feed(Existence& p_existence,
            double p_evidence,
            int p_count,
            double p_from,
            ExistenceRule const& p_rule = {})
{
    double time = p_from;
    for (int i = 0; i < p_count; ++i)
    {
        time += 0.1;
        EXPECT_TRUE(robotik::weigh(
            p_existence, p_evidence, robotik::Seconds(time), p_rule));
    }
    return time;
}

} // namespace

// -----------------------------------------------------------------------------
TEST(Existence, OneBadImageDoesNotMakeASureThingVanish)
{
    Existence cup;
    cup.confidence = 0.9;
    cup.confirmed = true;
    cup.hits = 10U;
    cup.stamp = 1.0_s;
    ASSERT_TRUE(robotik::weigh(cup, 0.1, 1.1_s, ExistenceRule{}));
    // α = 1 - exp(-0.1 / 0.45) = 0.199: 0.9 + 0.199 (0.1 - 0.9) = 0.74.
    EXPECT_NEAR(cup.confidence, 0.74, 0.005);
    EXPECT_TRUE(cup.confirmed);
}

// -----------------------------------------------------------------------------
TEST(Existence, AThingIsConfirmedAfterEnoughDetections)
{
    Existence cup;
    ASSERT_TRUE(robotik::weigh(cup, 1.0, 0.0_s, ExistenceRule{}));
    // A first evidence counts as one time constant.
    EXPECT_NEAR(cup.confidence, 1.0 - std::exp(-1.0), 1e-12);
    EXPECT_FALSE(cup.confirmed);
    feed(cup, 1.0, 1, 0.0);
    EXPECT_GT(cup.confidence, 0.7);
    EXPECT_FALSE(cup.confirmed) << "below the high limit";
    feed(cup, 1.0, 1, 0.1);
    EXPECT_GE(cup.confidence, 0.75);
    EXPECT_EQ(cup.hits, 3U);
    EXPECT_TRUE(cup.confirmed);

    // More hits are needed when the rule asks for them.
    ExistenceRule five;
    five.hits = 5U;
    Existence slow;
    feed(slow, 1.0, 4, 0.0, five);
    EXPECT_GE(slow.confidence, 0.75);
    EXPECT_FALSE(slow.confirmed);
    feed(slow, 1.0, 1, 0.4, five);
    EXPECT_TRUE(slow.confirmed);
}

// -----------------------------------------------------------------------------
TEST(Existence, TheConfirmationLeavesOnlyBelowTheLowLimit)
{
    Existence cup;
    double time = feed(cup, 1.0, 20, 0.0);
    ASSERT_TRUE(cup.confirmed);
    int misses = 0;
    while (cup.confidence > 0.35)
    {
        EXPECT_TRUE(cup.confirmed) << "between the limits after " << misses;
        time = feed(cup, 0.0, 1, time);
        ++misses;
    }
    EXPECT_FALSE(cup.confirmed);
    EXPECT_EQ(cup.hits, 0U);
    EXPECT_GE(misses, 5);
    EXPECT_LE(misses, 8);

    // Back up, it needs three new detections and the high limit again.
    time = feed(cup, 1.0, 2, time);
    EXPECT_FALSE(cup.confirmed);
    feed(cup, 1.0, 3, time);
    EXPECT_TRUE(cup.confirmed);
}

// -----------------------------------------------------------------------------
TEST(Existence, ALongGapCountsAsTheLongestGap)
{
    Existence a;
    Existence b;
    Existence c;
    feed(a, 1.0, 20, 0.0);
    feed(b, 1.0, 20, 0.0);
    feed(c, 1.0, 20, 0.0);
    // Two frames missed weigh more than one.
    ASSERT_TRUE(robotik::weigh(a, 0.0, 2.1_s, ExistenceRule{}));
    ASSERT_TRUE(robotik::weigh(b, 0.0, 2.2_s, ExistenceRule{}));
    EXPECT_GT(a.confidence, b.confidence);
    // A minute out of view weighs no more than two frames: one miss does
    // not wipe a sure thing.
    ASSERT_TRUE(robotik::weigh(c, 0.0, 62.0_s, ExistenceRule{}));
    EXPECT_NEAR(c.confidence, b.confidence, 1e-12);
    EXPECT_TRUE(c.confirmed);
}

// -----------------------------------------------------------------------------
TEST(Existence, AnInvalidInputLeavesTheStateUnchanged)
{
    double const nan = std::numeric_limits<double>::quiet_NaN();
    Existence cup;
    feed(cup, 1.0, 5, 0.0);
    Existence const before = cup;
    ExistenceRule crossed;
    crossed.enter = 0.3;
    crossed.leave = 0.6;
    ExistenceRule still;
    still.time_constant = 0.0_s;
    ExistenceRule no_gap;
    no_gap.longest_gap = 0.0_s;

    EXPECT_FALSE(robotik::weigh(cup, 1.5, 1.0_s, ExistenceRule{}));
    EXPECT_FALSE(robotik::weigh(cup, -0.1, 1.0_s, ExistenceRule{}));
    EXPECT_FALSE(robotik::weigh(cup, nan, 1.0_s, ExistenceRule{}));
    EXPECT_FALSE(robotik::weigh(cup, 1.0, 0.2_s, ExistenceRule{})); // back
    EXPECT_FALSE(
        robotik::weigh(cup, 1.0, robotik::Seconds(nan), ExistenceRule{}));
    EXPECT_FALSE(robotik::weigh(cup, 1.0, 1.0_s, crossed));
    EXPECT_FALSE(robotik::weigh(cup, 1.0, 1.0_s, still));
    EXPECT_FALSE(robotik::weigh(cup, 1.0, 1.0_s, no_gap));
    EXPECT_EQ(cup.confidence, before.confidence);
    EXPECT_EQ(cup.hits, before.hits);
    EXPECT_EQ(cup.confirmed, before.confirmed);
    EXPECT_EQ(cup.stamp.value(), before.stamp.value());
}
