// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ModelFiles.cpp
//! Finds the files that a robot file names (meshes, textures), with the
//! schemes asset://, package://, plugin:// and user://, and writes a copy of
//! the robot file with absolute paths. At load only, never in the control
//! cycle.
//!
//! @par Contract
//! - Promises: one place resolves the files of a robot file: the physics,
//!   the kinematics and the view read the copy and know no scheme. A file
//!   that is not found is a Result that names the link and the places tried.
//! - Expects: the packs are loaded (AssetResolver::addRoot) before a model is
//!   prepared.
// ****************************************************************************

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <pugixml.hpp>

#include <cstdlib>
#include <fstream>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <unistd.h>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The text after @p_scheme when @p_name starts with it.
static std::optional<std::string_view> after(std::string_view p_name,
                                             std::string_view p_scheme)
{
    if (!p_name.starts_with(p_scheme))
    {
        return std::nullopt;
    }
    return p_name.substr(p_scheme.size());
}

// -----------------------------------------------------------------------------
//! The first of @p_candidates that exists, or a message that lists them.
static Result<std::filesystem::path>
firstExisting(std::string_view p_name,
              std::vector<std::filesystem::path> const& p_candidates)
{
    std::string tried;
    for (std::filesystem::path const& candidate : p_candidates)
    {
        std::error_code error;
        if (std::filesystem::is_regular_file(candidate, error))
        {
            return candidate.lexically_normal();
        }
        tried += "\n  " + candidate.lexically_normal().string();
    }
    return failure("'" + std::string(p_name) + "' not found; tried:" + tried);
}

// -----------------------------------------------------------------------------
std::filesystem::path AssetResolver::getUserFolder()
{
    if (char const* data = std::getenv("XDG_DATA_HOME"); data && *data)
    {
        return std::filesystem::path(data) / "robotik";
    }
    char const* home = std::getenv("HOME");
    return std::filesystem::path(home ? home : ".") / ".local" / "share" /
           "robotik";
}

// -----------------------------------------------------------------------------
Result<std::filesystem::path>
AssetResolver::resolveFile(std::string_view p_name,
                           FileContext const& p_context) const
{
    std::vector<std::filesystem::path> candidates;
    if (auto const rest = after(p_name, "file://"))
    {
        std::filesystem::path const file(*rest);
        candidates.push_back(file.is_absolute() ? file : p_context.from / file);
    }
    else if (auto const rest = after(p_name, "asset://"))
    {
        std::size_t const slash = rest->find('/');
        std::string_view const id = rest->substr(0U, slash);
        AssetPack const* pack = find(id);
        if (pack == nullptr)
        {
            return failure("'" + std::string(p_name) + "': no asset pack '" +
                           std::string(id) + "'");
        }
        if (slash == std::string_view::npos)
        {
            return failure("'" + std::string(p_name) +
                           "': give a file after the pack id");
        }
        candidates.push_back(pack->root / rest->substr(slash + 1U));
    }
    else if (auto const rest = after(p_name, "package://"))
    {
        std::filesystem::path const inside(*rest);
        std::string const name =
            inside.empty() ? std::string() : inside.begin()->string();
        std::filesystem::path const without_package =
            inside.lexically_relative(name);
        for (AssetPack const& pack : m_packs)
        {
            if (pack.ros_package == name || pack.id == name)
            {
                candidates.push_back(pack.root / without_package);
            }
        }
        candidates.push_back(p_context.from / inside);
        candidates.push_back(p_context.from.parent_path() / inside);
        candidates.push_back(p_context.from / without_package);
        candidates.push_back(p_context.from.parent_path() / without_package);
    }
    else if (auto const rest = after(p_name, "plugin://"))
    {
        if (p_context.plugin.empty())
        {
            return failure("'" + std::string(p_name) +
                           "': plugin:// is only known inside a plugin");
        }
        candidates.push_back(p_context.plugin / *rest);
    }
    else if (auto const rest = after(p_name, "user://"))
    {
        candidates.push_back(getUserFolder() / *rest);
    }
    else if (p_name.find("://") != std::string_view::npos)
    {
        return failure("'" + std::string(p_name) +
                       "': unknown scheme (asset://, package://, plugin://, "
                       "user:// or file://)");
    }
    else
    {
        std::filesystem::path const file(p_name);
        candidates.push_back(file.is_absolute() ? file : p_context.from / file);
    }
    return firstExisting(p_name, candidates);
}

// -----------------------------------------------------------------------------
//! The name of the link that holds @p_node, for a message.
static std::string linkOf(pugi::xml_node p_node)
{
    for (pugi::xml_node node = p_node; node; node = node.parent())
    {
        if (std::string_view(node.name()) == "link")
        {
            return node.attribute("name").as_string();
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
Result<std::filesystem::path>
AssetResolver::prepareModel(std::filesystem::path const& p_urdf,
                            std::filesystem::path const& p_plugin) const
{
    pugi::xml_document document;
    pugi::xml_parse_result const parsed =
        document.load_file(p_urdf.string().c_str());
    if (!parsed)
    {
        return failure("URDF '" + p_urdf.string() +
                       "': " + parsed.description());
    }
    FileContext const context{ std::filesystem::absolute(p_urdf).parent_path(),
                               p_plugin };
    bool changed = false;
    for (char const* query : { "//mesh", "//texture" })
    {
        for (pugi::xpath_node const& found : document.select_nodes(query))
        {
            pugi::xml_attribute filename = found.node().attribute("filename");
            std::string const name = filename.as_string();
            if (name.empty() || std::filesystem::path(name).is_absolute())
            {
                continue;
            }
            auto file = resolveFile(name, context);
            if (!file)
            {
                return failure("URDF '" + p_urdf.string() + "': link '" +
                               linkOf(found.node()) + "': " + file.error());
            }
            filename.set_value(file.value().string().c_str());
            changed = true;
        }
    }
    if (!changed)
    {
        return p_urdf;
    }

    // One copy per content: the same model loaded again reuses its file, and
    // two models with the same name do not overwrite each other.
    std::ostringstream text;
    document.save(text, "  ");
    std::size_t const key =
        std::hash<std::string>{}(std::filesystem::absolute(p_urdf).string() +
                                 '\n' + text.str());
    std::filesystem::path const folder =
        std::filesystem::temp_directory_path() / "robotik-models";
    std::error_code error;
    std::filesystem::create_directories(folder, error);
    std::filesystem::path const copy =
        folder / (p_urdf.stem().string() + "-" + std::to_string(key) + ".urdf");
    if (!std::filesystem::exists(copy, error))
    {
        // Written beside then renamed: a parallel load never reads half a
        // file.
        std::filesystem::path const part =
            copy.string() + "." + std::to_string(std::hash<std::string>{}(
                                      copy.string() + std::to_string(::getpid())));
        std::ofstream(part) << text.str();
        std::filesystem::rename(part, copy, error);
        if (error)
        {
            return failure("URDF '" + p_urdf.string() +
                           "': cannot write its copy " + copy.string() +
                           ": " + error.message());
        }
    }
    return copy;
}

} // namespace robotik
