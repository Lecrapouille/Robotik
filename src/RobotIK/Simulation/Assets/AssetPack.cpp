// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Assets/AssetPack.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Common/File.hpp"

namespace robotik
{

// -------------------------------------------------------------------------
bool isLicenseVerified(AssetPack const& p_pack)
{
    return !p_pack.license.empty() && p_pack.license != "NOASSERTION";
}

// -----------------------------------------------------------------------------
//! Reads the map @p_key of a manifest (key to file) into @p_files; each
//! file must exist inside the pack.
static Result<void>
files(AssetPack const& p_pack,
      ConfigNode const& p_manifest,
      std::string_view p_key,
      std::string const& p_what,
      std::map<std::string, std::filesystem::path, std::less<>>& p_files)
{
    for (auto const& [key, file_node] : p_manifest.at(p_key).entries())
    {
        std::filesystem::path const file = p_pack.root / file_node.scalar();
        if (!isRegularFile(file) || !pathInsideRoot(p_pack.root, file))
        {
            return failure((p_pack.root / "pack.yaml").string() + ": " +
                           p_what + " '" + key + "' is not a file of the pack");
        }
        p_files.emplace(key, file_node.scalar());
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads the list @c robots: of a manifest: each robot file must be in the
//! pack, and each robot it names (no '.', unique in the pack) goes into
//! @c robots.
static Result<void> robotFiles(AssetPack& p_pack, ConfigNode const& p_list)
{
    std::string const where = (p_pack.root / "pack.yaml").string();
    if (!p_list.isNull() && !p_list.isSequence())
    {
        return failure(where + ": robots must be a list of robot files");
    }
    for (ConfigNode const& item : p_list.items())
    {
        std::filesystem::path const file = p_pack.root / item.scalar();
        if (!isRegularFile(file) || !pathInsideRoot(p_pack.root, file))
        {
            return failure(where + ": robot file '" + item.scalar() +
                           "' is not a file of the pack");
        }
        ConfigNode content;
        ROBOTIK_TRY_ASSIGN(content, ConfigNode::load(file));
        if (!content.at("robots").isMap())
        {
            return failure(file.string() + ": no 'robots:' section");
        }
        for (auto const& [name, robot] : content.at("robots").entries())
        {
            if (name.find('.') != std::string::npos)
            {
                return failure(file.string() + ": the robot name '" + name +
                               "' has a '.'");
            }
            if (!p_pack.robots.emplace(name, item.scalar()).second)
            {
                return failure(where + ": two robots are named '" + name + "'");
            }
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<AssetPack> loadAssetPack(std::filesystem::path const& p_manifest)
{
    ConfigNode node;
    ROBOTIK_TRY_ASSIGN(node, ConfigNode::load(p_manifest));
    std::string const where = p_manifest.string();
    ROBOTIK_TRY(node.checkKeys({ "id",
                                 "version",
                                 "license",
                                 "source",
                                 "description",
                                 "models",
                                 "robots",
                                 "ros_package" },
                               where));

    AssetPack pack;
    pack.root = canonicalPath(p_manifest.parent_path());
    pack.id = node.text("id");
    pack.license = node.text("license");
    pack.source = node.text("source");
    pack.description = node.text("description");
    pack.ros_package = node.text("ros_package");
    std::optional<Version> const version = parseVersion(node.text("version"));
    if (pack.id.empty() || !version || pack.license.empty())
    {
        return failure(where + ": id, version and license are required");
    }
    pack.version = *version;

    ROBOTIK_TRY(files(pack, node, "models", "model", pack.models));
    ROBOTIK_TRY(robotFiles(pack, node.at("robots")));
    return pack;
}

// ----------------------------------------------------------------------------
std::filesystem::path findRobot(AssetPack const& p_pack,
                                std::string const& p_key)
{
    auto const found = p_pack.robots.find(p_key);
    return found == p_pack.robots.end() ? std::filesystem::path{}
                                        : p_pack.root / found->second;
}

// ----------------------------------------------------------------------------
std::filesystem::path findModel(AssetPack const& p_pack,
                                std::string const& p_key)
{
    auto const found = p_pack.models.find(p_key);
    return found == p_pack.models.end() ? std::filesystem::path{}
                                        : p_pack.root / found->second;
}

} // namespace robotik
