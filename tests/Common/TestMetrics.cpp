// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Common/Metrics.hpp"

#include <string>
#include <vector>

//! Names of the table, in order.
static std::vector<std::string> namesOf(robotik::Metrics const& p_metrics)
{
    return { p_metrics.names().begin(), p_metrics.names().end() };
}

// ----------------------------------------------------------------------------
TEST(Metrics, SetOverwritesAndKeepsInsertionOrder)
{
    robotik::Metrics metrics;
    metrics.set("laps", 3.0);
    metrics.set("time", 1.0);
    metrics.set("laps", 4.0);
    EXPECT_EQ(namesOf(metrics), (std::vector<std::string>{ "laps", "time" }));
    EXPECT_EQ(metrics.get("laps"), 4.0);
    EXPECT_FALSE(metrics.get("speed").has_value());
}

// ----------------------------------------------------------------------------
TEST(Metrics, ClearForgetsValuesButANewFillMayChangeOrderAndNames)
{
    robotik::Metrics metrics;
    metrics.set("a", 1.0);
    metrics.set("b", 2.0);
    metrics.set("c", 3.0);

    // Same names, same order: the usual step.
    metrics.clear();
    EXPECT_TRUE(metrics.names().empty());
    EXPECT_FALSE(metrics.get("a").has_value());
    metrics.set("a", 10.0);
    metrics.set("b", 20.0);
    metrics.set("c", 30.0);
    EXPECT_EQ(namesOf(metrics), (std::vector<std::string>{ "a", "b", "c" }));
    EXPECT_EQ(metrics.values()[2], 30.0);

    // Other order, a name set twice, a name dropped, a new name.
    metrics.clear();
    metrics.set("c", 300.0);
    metrics.set("c", 301.0);
    metrics.set("d", 400.0);
    metrics.set("a", 100.0);
    EXPECT_EQ(namesOf(metrics), (std::vector<std::string>{ "c", "d", "a" }));
    EXPECT_EQ(metrics.get("c"), 301.0);
    EXPECT_EQ(metrics.get("a"), 100.0);
    EXPECT_FALSE(metrics.get("b").has_value());

    // A dropped name comes back after the stored ones.
    metrics.clear();
    metrics.set("b", 2.0);
    metrics.set("c", 3.0);
    EXPECT_EQ(namesOf(metrics), (std::vector<std::string>{ "b", "c" }));
    EXPECT_EQ(metrics.get("b"), 2.0);
    EXPECT_FALSE(metrics.get("d").has_value());
}
