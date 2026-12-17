// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

// -----------------------------------------------------------------------------
//! Path of one file under tests/Assets/fixtures.
static std::filesystem::path fixture(char const* p_name)
{
    return repoFile(std::filesystem::path("tests/Assets/fixtures") / p_name);
}

// -----------------------------------------------------------------------------
TEST(Version, ParsesShortFormsAndRejectsGarbage)
{
    EXPECT_EQ(robotik::toString(*robotik::parseVersion("1")), "1.0.0");
    EXPECT_EQ(robotik::toString(*robotik::parseVersion("1.2")), "1.2.0");
    EXPECT_EQ(robotik::toString(*robotik::parseVersion("1.2.3")), "1.2.3");
    EXPECT_FALSE(robotik::parseVersion(""));
    EXPECT_FALSE(robotik::parseVersion("1."));
    EXPECT_FALSE(robotik::parseVersion("1.2.3.4"));
    EXPECT_FALSE(robotik::parseVersion("v1"));
}

// -----------------------------------------------------------------------------
TEST(Version, SameMajorAndNotOlderSatisfies)
{
    robotik::Version const required = *robotik::parseVersion("1.2");
    EXPECT_TRUE(robotik::satisfies(*robotik::parseVersion("1.2.0"), required));
    EXPECT_TRUE(robotik::satisfies(*robotik::parseVersion("1.9.1"), required));
    EXPECT_FALSE(robotik::satisfies(*robotik::parseVersion("1.1.9"), required));
    EXPECT_FALSE(robotik::satisfies(*robotik::parseVersion("2.0.0"), required));
}

// -----------------------------------------------------------------------------
TEST(AssetResolver, LongestPackIdWins)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("roots1"));
    ASSERT_EQ(assets.getPacks().size(), 2U);
    EXPECT_EQ(assets.resolveModel("robotik.robots.arm").take().filename(),
              "arm.urdf");
    EXPECT_EQ(assets.resolveModel("robotik.robots.abb.irb").take().filename(),
              "irb.urdf");
    EXPECT_FALSE(assets.resolveModel("robotik.robots.abb"));
    EXPECT_FALSE(assets.resolveModel("robotik.nothing.arm"));
}

// -----------------------------------------------------------------------------
TEST(AssetResolver, PathsStayRelativeToTheReferencingFile)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("roots1"));
    std::filesystem::path const base("/tmp/scenarios");
    EXPECT_EQ(assets.resolve("../robots/x.urdf", base).take(), "/tmp/robots/x.urdf");
    EXPECT_EQ(assets.resolve("local.urdf", base).take(), "/tmp/scenarios/local.urdf");
    EXPECT_EQ(assets.resolve("robotik.robots.arm", base).take().filename(),
              "arm.urdf");
    EXPECT_TRUE(assets.resolve("", base).take().empty());
}

// -----------------------------------------------------------------------------
TEST(AssetResolver, FirstRootWinsAndAnotherVersionIsAConflict)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("roots1"));
    assets.addRoot(fixture("roots2"));
    ASSERT_EQ(assets.getErrors().size(), 1U);
    EXPECT_NE(assets.getErrors().front().find("conflicts"), std::string::npos);
    EXPECT_EQ(robotik::toString(assets.find("robotik.robots")->version),
              "1.2.0");
    // Scanning the same root twice is not a conflict.
    assets.addRoot(fixture("roots1"));
    EXPECT_EQ(assets.getErrors().size(), 1U);
}

// -----------------------------------------------------------------------------
TEST(AssetResolver, RequireChecksTheVersion)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("roots1"));
    std::string why;
    EXPECT_NE(assets.findCompatible(
                  "robotik.robots", *robotik::parseVersion("1.1"), why),
              nullptr);
    EXPECT_EQ(assets.findCompatible(
                  "robotik.robots", *robotik::parseVersion("2.0"), why),
              nullptr);
    EXPECT_NE(why.find("1.2.0"), std::string::npos);
    EXPECT_EQ(assets.findCompatible(
                  "robotik.tools", *robotik::parseVersion("1"), why),
              nullptr);
    EXPECT_NE(why.find("not installed"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(AssetPack, UnverifiedLicenseIsFlagged)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("roots1"));
    EXPECT_TRUE(robotik::isLicenseVerified(*assets.find("robotik.robots")));
    EXPECT_FALSE(
        robotik::isLicenseVerified(*assets.find("robotik.robots.abb")));
}

// -----------------------------------------------------------------------------
TEST(AssetPack, ModelLeavingThePackIsRejected)
{
    robotik::AssetResolver assets;
    assets.addRoot(fixture("escape"));
    EXPECT_TRUE(assets.getPacks().empty());
    ASSERT_EQ(assets.getErrors().size(), 1U);
    EXPECT_NE(assets.getErrors().front().find("passwd"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(AssetResolver, RepositoryPacksHaveTheirModels)
{
    for (robotik::AssetPack const& pack : testAssets().getPacks())
    {
        for (auto const& [key, file] : pack.models)
        {
            EXPECT_TRUE(
                std::filesystem::is_regular_file(robotik::findModel(pack, key)))
                << pack.id << "." << key;
        }
        for (auto const& [key, file] : pack.robots)
        {
            EXPECT_TRUE(
                std::filesystem::is_regular_file(robotik::findRobot(pack, key)))
                << pack.id << "." << key;
        }
    }
    EXPECT_TRUE(testAssets().getErrors().empty())
        << (testAssets().getErrors().empty()
                ? ""
                : testAssets().getErrors().front());
    EXPECT_NE(testAssets().find("robotik.painter"), nullptr);
}
