// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"

#include <sys/wait.h>

#include <algorithm>
#include <cstdlib>
#include <string>
#include <vector>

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
//! True when Git ignores @p_file: a plugin build makes it (Reception.mk
//! downloads Soldier.glb and the ONNX networks). Outside a Git tree nobody
//! can tell, and the answer is true.
static bool isIgnoredByGit(std::filesystem::path const& p_file)
{
    std::string const command = "git -C \"" + repoFile(".").string() +
                                "\" check-ignore -q \"" + p_file.string() +
                                "\" > /dev/null 2>&1";
    int const status = std::system(command.c_str());
    return !(WIFEXITED(status) && WEXITSTATUS(status) == 1);
}

// -----------------------------------------------------------------------------
//! True when the manifest @p_manifest names a file that is absent and that
//! Git ignores: the pack waits for the build of its plugin, and the resolver
//! refuses it until then. An absent file that Git does not ignore is a
//! mistake in the manifest, and the answer is false.
static bool waitsForABuild(std::filesystem::path const& p_manifest)
{
    robotik::Result<robotik::ConfigNode> node =
        robotik::ConfigNode::load(p_manifest);
    if (!node)
    {
        return false;
    }
    std::vector<std::string> files;
    for (auto const& [key, file] : node.value().at("models").entries())
    {
        files.push_back(file.scalar());
    }
    for (robotik::ConfigNode const& file : node.value().at("robots").items())
    {
        files.push_back(file.scalar());
    }
    bool waits = false;
    for (std::string const& name : files)
    {
        std::filesystem::path const file = p_manifest.parent_path() / name;
        if (!std::filesystem::is_regular_file(file))
        {
            if (!isIgnoredByGit(file))
            {
                return false;
            }
            waits = true;
        }
    }
    return waits;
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

    // A pack of a plugin that was not built yet is refused: make check does
    // not build the plugins of PLUGINS. Any other error is a mistake.
    std::vector<std::filesystem::path> waiting;
    for (auto const& entry :
         std::filesystem::directory_iterator(repoFile("demos")))
    {
        std::filesystem::path const manifest = entry.path() / "data/pack.yaml";
        if (std::filesystem::is_regular_file(manifest) &&
            waitsForABuild(manifest))
        {
            waiting.push_back(std::filesystem::weakly_canonical(manifest));
        }
    }
    for (std::string const& error : testAssets().getErrors())
    {
        // An error starts with the path of its manifest.
        std::filesystem::path const manifest =
            std::filesystem::weakly_canonical(
                error.substr(0, error.find(": ")));
        EXPECT_TRUE(std::ranges::find(waiting, manifest) != waiting.end())
            << error;
    }
    EXPECT_NE(testAssets().find("robotik.painter"), nullptr);
}
