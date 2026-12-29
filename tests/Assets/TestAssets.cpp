// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <sys/wait.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iterator>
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

// -----------------------------------------------------------------------------
//! Writes @p_text into @p_file, making its folders.
static void writeFile(std::filesystem::path const& p_file, std::string const& p_text)
{
    std::filesystem::create_directories(p_file.parent_path());
    std::ofstream(p_file) << p_text;
}

// -----------------------------------------------------------------------------
//! A pack, a plugin and a user folder in a temporary folder, for the schemes
//! of the files named inside a robot file.
class ModelFiles: public ::testing::Test
{
protected:

    // -----------------------------------------------------------------------------
    void SetUp() override
    {
        m_root = std::filesystem::temp_directory_path() / "robotik-model-files";
        std::filesystem::remove_all(m_root);
        // A pack that holds the meshes of the ROS package arm_description.
        writeFile(m_root / "packs/test.meshes/pack.yaml",
                  "id: test.meshes\nversion: 1.0.0\nlicense: CC0-1.0\n"
                  "ros_package: arm_description\nmodels:\n  base: meshes/base.stl\n");
        writeFile(m_root / "packs/test.meshes/meshes/base.stl", "solid\n");
        writeFile(m_root / "plugin/data/meshes/tip.stl", "solid\n");
        writeFile(m_root / "user/robotik/meshes/mine.stl", "solid\n");
        writeFile(m_root / "plugin/data/robot/near.stl", "solid\n");
        m_assets.addRoot(m_root / "packs");
        ::setenv("XDG_DATA_HOME", (m_root / "user").c_str(), 1);
        m_context = { m_root / "plugin/data/robot", m_root / "plugin" };
    }

    // -----------------------------------------------------------------------------
    void TearDown() override
    {
        ::unsetenv("XDG_DATA_HOME");
        std::filesystem::remove_all(m_root);
    }

    std::filesystem::path m_root;
    robotik::AssetResolver m_assets;
    robotik::AssetResolver::FileContext m_context;
};

// -----------------------------------------------------------------------------
TEST_F(ModelFiles, EachSchemeFindsItsFile)
{
    auto const find = [this](std::string_view p_name)
    { return m_assets.resolveFile(p_name, m_context); };
    auto const at = [this](char const* p_path)
    { return (m_root / p_path).lexically_normal(); };

    EXPECT_EQ(find("near.stl").value(), at("plugin/data/robot/near.stl"));
    EXPECT_EQ(find("file://near.stl").value(), at("plugin/data/robot/near.stl"));
    EXPECT_EQ(find("asset://test.meshes/meshes/base.stl").value(),
              at("packs/test.meshes/meshes/base.stl"));
    // The ROS name of the pack, then its id.
    EXPECT_EQ(find("package://arm_description/meshes/base.stl").value(),
              at("packs/test.meshes/meshes/base.stl"));
    EXPECT_EQ(find("package://test.meshes/meshes/base.stl").value(),
              at("packs/test.meshes/meshes/base.stl"));
    EXPECT_EQ(find("plugin://data/meshes/tip.stl").value(), at("plugin/data/meshes/tip.stl"));
    EXPECT_EQ(find("user://meshes/mine.stl").value(), at("user/robotik/meshes/mine.stl"));
}

// -----------------------------------------------------------------------------
TEST_F(ModelFiles, AFileNotFoundListsThePlacesTried)
{
    auto missing = m_assets.resolveFile("package://other/meshes/x.stl", m_context);
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.error().find("tried:"), std::string::npos) << missing.error();
    EXPECT_NE(missing.error().find("robot/other/meshes/x.stl"), std::string::npos);

    auto pack = m_assets.resolveFile("asset://no.such.pack/x.stl", m_context);
    ASSERT_FALSE(pack);
    EXPECT_NE(pack.error().find("no asset pack 'no.such.pack'"), std::string::npos);

    auto scheme = m_assets.resolveFile("http://example.org/x.stl", m_context);
    ASSERT_FALSE(scheme);
    EXPECT_NE(scheme.error().find("unknown scheme"), std::string::npos);

    auto outside = m_assets.resolveFile("plugin://x.stl", { m_root, {} });
    ASSERT_FALSE(outside);
    EXPECT_NE(outside.error().find("only known inside a plugin"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST_F(ModelFiles, APreparedModelHasAbsoluteMeshes)
{
    std::filesystem::path const urdf = m_root / "plugin/data/robot/arm.urdf";
    writeFile(urdf, R"(<robot name="arm">
  <link name="base"><visual><geometry><mesh filename="package://arm_description/meshes/base.stl"/></geometry></visual></link>
  <link name="tip"><collision><geometry><mesh filename="plugin://data/meshes/tip.stl"/></geometry></collision></link>
</robot>)");
    auto const prepared = m_assets.prepareModel(urdf, m_root / "plugin");
    ASSERT_TRUE(prepared) << prepared.error();
    EXPECT_NE(prepared.value(), urdf);
    std::ifstream file(prepared.value());
    std::string const text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    EXPECT_NE(text.find((m_root / "packs/test.meshes/meshes/base.stl").string()), std::string::npos) << text;
    EXPECT_NE(text.find((m_root / "plugin/data/meshes/tip.stl").string()), std::string::npos) << text;
    EXPECT_EQ(text.find("://"), std::string::npos) << text;

    // A model without a path to change is read as it is.
    std::filesystem::path const plain = m_root / "plain.urdf";
    writeFile(plain, R"(<robot name="plain"><link name="base"/></robot>)");
    EXPECT_EQ(m_assets.prepareModel(plain).value(), plain);

    // A missing mesh names its link.
    writeFile(urdf, R"(<robot name="arm">
  <link name="forearm"><visual><geometry><mesh filename="meshes/none.stl"/></geometry></visual></link>
</robot>)");
    auto const missing = m_assets.prepareModel(urdf);
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.error().find("link 'forearm'"), std::string::npos) << missing.error();
}
