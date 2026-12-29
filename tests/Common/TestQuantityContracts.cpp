// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/Sensors/Noise.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "main.hpp"

#include <type_traits>

using namespace robotik::literals;

// A lidar buffer keeps its precision and storage cost after acquiring units.
static_assert(sizeof(robotik::Lengthf) == sizeof(float));
static_assert(
    std::is_same_v<decltype(robotik::RangeScanReading{}.ranges)::value_type,
                   robotik::Lengthf>);

// -----------------------------------------------------------------------------
TEST(QuantityContracts, ConfigKeepsUnitsAndReportsMalformedNumbers)
{
    robotik::ConfigNode node;
    node.put("period", robotik::ConfigNode("0.25"));
    node.put("range", robotik::ConfigNode("bad"));
    auto const period = node.quantity("period", 1.0_s);
    ASSERT_TRUE(period);
    EXPECT_EQ(period.value(), 0.25_s);
    EXPECT_EQ(node.quantity("missing", 0.5_m).value(), 0.5_m);
    EXPECT_FALSE(node.quantity("range", 0.5_m));
}

// -----------------------------------------------------------------------------
TEST(QuantityContracts, TypedNoiseKeepsTheSeededNumericalSequence)
{
    auto const scalar = robotik::gaussianNoise(0.01);
    auto const length = robotik::gaussianNoise(0.01_m);
    robotik::Random raw_random(robotik::Seed{ 42 });
    robotik::Random length_random(robotik::Seed{ 42 });
    for (int i = 0; i < 10; ++i)
    {
        EXPECT_DOUBLE_EQ(
            robotik::applyNoise(scalar, 2.0, raw_random),
            robotik::applyNoise(length, 2.0_m, length_random).value());
    }
}
