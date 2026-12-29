// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <map>
#include <string>

// -----------------------------------------------------------------------------
//! Replaces the names of @p_values; keeps the others for another reader.
static robotik::Result<robotik::ConfigNode>
replaced(std::string const& p_yaml,
         std::map<std::string, std::string, std::less<>> const& p_values)
{
    return robotik::substitute(
        robotik::ConfigNode::parse(p_yaml).take(),
        [&p_values](std::string_view p_name)
            -> robotik::Result<std::optional<robotik::ConfigNode>>
        {
            auto const found = p_values.find(p_name);
            if (found == p_values.end())
            {
                return std::optional<robotik::ConfigNode>();
            }
            return std::optional(robotik::ConfigNode(found->second));
        });
}

// -----------------------------------------------------------------------------
TEST(ConfigSubstitute, ANameInsideANameIsReplacedFirst)
{
    robotik::ConfigNode const done =
        replaced("say: \"I come to see ${knows.${slot}}.\"",
                 { { "slot", "host" }, { "knows.host", "Ms Martin" } })
            .take();
    EXPECT_EQ(done.text("say"), "I come to see Ms Martin.");
    // The outer name is not known here: kept for another reader, with the
    // inner one replaced.
    robotik::ConfigNode const kept =
        replaced("say: \"${knows.${slot}}\"", { { "slot", "host" } }).take();
    EXPECT_EQ(kept.text("say"), "${knows.host}");
}

// -----------------------------------------------------------------------------
TEST(ConfigSubstitute, TheKeysOfAMapAreReplacedToo)
{
    robotik::ConfigNode const done =
        replaced("tells: { \"${slot}\": \"${value}\" }",
                 { { "slot", "time" }, { "value", "10:00" } })
            .take();
    EXPECT_EQ(done.at("tells").text("time"), "10:00");
}

// -----------------------------------------------------------------------------
TEST(ConfigSubstitute, ForEachMakesOneCopyPerCombination)
{
    auto const entries =
        robotik::expandForEach(
            robotik::ConfigNode::parse(
                "{ for_each: { a: [1, 2], b: [x, y] }, id: \"e_${a}_${b}\" }")
                .take())
            .take();
    ASSERT_EQ(entries.size(), 4U);
    EXPECT_EQ(entries[0].text("id"), "e_1_x");
    EXPECT_EQ(entries[1].text("id"), "e_1_y") << "the last name changes first";
    EXPECT_EQ(entries[3].text("id"), "e_2_y");
    EXPECT_FALSE(entries[0].has("for_each"));
    EXPECT_FALSE(robotik::expandForEach(
        robotik::ConfigNode::parse("{ for_each: { a: [] }, id: x }").take()));
    EXPECT_EQ(
        robotik::expandForEach(robotik::ConfigNode::parse("{ id: x }").take())
            .take()
            .size(),
        1U);
}
