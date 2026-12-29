// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Plugin/PluginCatalog.hpp"

#include "RobotIK/Common/File.hpp"
#include "RobotIK/Common/Os.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginABI.h"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <optional>
#include <span>
#include <system_error>

namespace robotik
{

// -----------------------------------------------------------------------------
//! True when the map @p_node writes the key @p_key, even with no value.
static bool writes(ConfigNode const& p_node, std::string_view p_key)
{
    return std::ranges::any_of(p_node.entries(),
                               [p_key](auto const& p_entry) noexcept
                               { return p_entry.first == p_key; });
}

// -----------------------------------------------------------------------------
//! True when the text is a plausible shared-library file name.
static bool libraryName(std::string_view p_name)
{
    return p_name.size() >= 4U && p_name.ends_with(".so") &&
           std::ranges::all_of(p_name,
                               [](unsigned char p_letter)
                               {
                                   return std::isalnum(p_letter) != 0 ||
                                          std::string_view("._+-").find(
                                              static_cast<char>(p_letter)) !=
                                              std::string_view::npos;
                               });
}

// -----------------------------------------------------------------------------
//! A relative name. Whether it stays in the package is checked on its
//! canonical path (".." and symbolic links are followed).
static bool relativeName(std::string const& p_file)
{
    if (p_file.empty())
    {
        return false;
    }
    std::filesystem::path const path(p_file);
    if (path.is_absolute())
    {
        return false;
    }
    return !path.has_root_name() && !path.has_root_directory();
}

// -----------------------------------------------------------------------------
//! Search beside plugin.yaml first, as in an installed package. Otherwise
//! search beside the executable, for packages read from the source tree with
//! libraries in build/.
static std::filesystem::path resolveLibrary(std::filesystem::path const& p_root,
                                            std::string const& p_name)
{
    std::filesystem::path const beside = p_root / p_name;
    std::error_code error;
    if (std::filesystem::is_regular_file(beside, error))
    {
        return beside;
    }
    if (std::filesystem::path const exe = os::getExecutableDirectory();
        !exe.empty())
    {
        std::filesystem::path const candidate = exe / p_name;
        if (std::filesystem::is_regular_file(candidate, error))
        {
            return candidate;
        }
    }
    return beside;
}

// -----------------------------------------------------------------------------
//! Turns a file stem into a title; underscores and dashes become spaces.
static std::string titleFromStem(std::string p_stem)
{
    std::ranges::replace_if(
        p_stem,
        [](char p_letter) noexcept
        { return p_letter == '_' || p_letter == '-'; },
        ' ');
    return p_stem;
}

// -----------------------------------------------------------------------------
//! The runnable files of a folder (*.scenario.yaml, *.rl.yaml,
//! *.experiment.yaml, or a YAML file without a role), by name. Trees, domains
//! and trajectories live beside the scenarios but are not runnable
//! (FileRole.hpp).
static std::vector<PluginScenario>
runnableFiles(std::filesystem::path const& p_folder, bool p_owns_clock)
{
    std::vector<std::filesystem::path> files;
    std::error_code error;
    std::filesystem::directory_iterator cursor(p_folder, error);
    for (; !error && cursor != std::filesystem::directory_iterator();
         cursor.increment(error))
    {
        if (runnableRole(cursor->path()))
        {
            files.push_back(cursor->path());
        }
    }
    std::ranges::sort(files);
    std::vector<PluginScenario> entries;
    for (std::filesystem::path const& file : files)
    {
        PluginScenario entry;
        entry.id = roleStem(file);
        entry.name = titleFromStem(entry.id);
        entry.file = file;
        entry.owns_clock = p_owns_clock;
        entries.push_back(std::move(entry));
    }
    return entries;
}

// -----------------------------------------------------------------------------
//! One listed entry of a "scenarios:" or "experiments:" section.
static Result<PluginScenario> readEntry(ConfigNode const& p_node,
                                        std::filesystem::path const& p_folder,
                                        std::string const& p_section,
                                        bool p_owns_clock)
{
    PluginScenario entry;
    entry.owns_clock = p_owns_clock;
    std::string file;
    ROBOTIK_TRY(p_node.read(p_section + " entry '" + p_node.text("id") + "'",
                            { { "id", entry.id },
                              { "name", entry.name },
                              { "file", file },
                              { "menu", entry.menu },
                              "clock" }));
    if (entry.id.empty() || entry.name.empty() || file.empty())
    {
        return failure("invalid entry (id, name and file are required)");
    }
    if (std::string const clock = p_node.text("clock"); !clock.empty())
    {
        entry.owns_clock = clock == "plugin";
    }
    entry.file = (p_folder / file).lexically_normal();
    return entry;
}

// -----------------------------------------------------------------------------
//! Entries of a "scenarios:" or "experiments:" section: listed, or every
//! runnable file of the folder. Files must stay in the package.
static Result<std::vector<PluginScenario>>
readEntries(ConfigNode const& p_manifest,
            std::string const& p_section,
            PluginPackage const& p_package)
{
    std::vector<PluginScenario> entries;
    ConfigNode const& section = p_manifest.at(p_section);
    if (section.isNull())
    {
        return entries;
    }
    std::string directory;
    ROBOTIK_TRY(
        section.read(p_section, { { "directory", directory }, "entries" }));
    std::filesystem::path const& root = p_package.root;
    if (!directory.empty() && directory != "." &&
        (!relativeName(directory) || !pathInsideRoot(root, root / directory)))
    {
        return failure("a directory must stay inside the package");
    }
    std::filesystem::path const folder =
        directory.empty() ? root : (root / directory).lexically_normal();
    if (writes(section, "entries"))
    {
        ROBOTIK_TRY_ASSIGN(entries,
                           readEach(section.at("entries"),
                                    [&](ConfigNode const& p_item)
                                    {
                                        return readEntry(p_item,
                                                         folder,
                                                         p_section,
                                                         p_package.owns_clock);
                                    }));
    }
    else
    {
        entries = runnableFiles(folder, p_package.owns_clock);
    }
    for (PluginScenario& entry : entries)
    {
        std::error_code error;
        if (!std::filesystem::is_regular_file(entry.file, error) ||
            !pathInsideRoot(root, entry.file))
        {
            return failure(entry.file.string() +
                           " is outside the plugin package or missing");
        }
        entry.canonical = canonicalPath(entry.file);
    }
    return entries;
}

// -----------------------------------------------------------------------------
//! One dependencies.system or dependencies.thirdparties entry. It can contain
//! named settings or one value: the repository or package name.
static Result<ThirdParty> readLibrary(ConfigNode const& p_item)
{
    ThirdParty entry;
    if (!p_item.isMap())
    {
        entry.name = p_item.scalar();
        return entry;
    }
    std::string repo;
    std::string url;
    ROBOTIK_TRY(p_item.read("dependencies",
                            { { "name", entry.name },
                              { "repo", repo },
                              { "url", url },
                              { "license", entry.license },
                              { "description", entry.description } }));
    if (!repo.empty())
    {
        // owner/name:option@reference
        if (std::size_t const at = repo.find('@'); at != std::string::npos)
        {
            entry.reference = repo.substr(at + 1U);
            repo.resize(at);
        }
        repo.resize(std::min(repo.size(), repo.find(':')));
        entry.name = repo;
        entry.url = "https://github.com/" + repo;
    }
    entry.url = url.empty() ? entry.url : url;
    return entry;
}

// -----------------------------------------------------------------------------
//! Reads @c plugin: the identity of the package.
static Result<void> readIdentity(ConfigNode const& p_node,
                                 PluginPackage& p_package)
{
    std::string written;
    ROBOTIK_TRY(p_node.read("plugin",
                            { { "id", p_package.id },
                              { "name", p_package.name },
                              { "category", p_package.category },
                              { "description", p_package.description },
                              { "version", written },
                              { "api_version", p_package.api_version } }));
    if (p_package.category.empty())
    {
        p_package.category = "Demo";
    }
    std::optional<Version> const version = parseVersion(written);
    if (p_package.id.empty() || p_package.name.empty() || !version)
    {
        return failure("plugin.id, plugin.name and plugin.version are "
                       "required");
    }
    p_package.version = *version;
    if (p_package.api_version != ROBOTIK_PLUGIN_ABI_VERSION)
    {
        return failure(
            "built for plugin API " + std::to_string(p_package.api_version) +
            ", this host speaks " + std::to_string(ROBOTIK_PLUGIN_ABI_VERSION));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! One pack that the package needs: its id, or its id and its version.
static Result<PackRequirement> readPack(ConfigNode const& p_item)
{
    PackRequirement requirement;
    std::string wanted = "0";
    if (p_item.isMap())
    {
        ROBOTIK_TRY(
            p_item.read("resources.packs",
                        { { "id", requirement.id }, { "version", wanted } }));
    }
    else
    {
        requirement.id = p_item.scalar();
    }
    std::optional<Version> const minimum =
        parseVersion(wanted.empty() ? "0" : wanted);
    if (requirement.id.empty() || !minimum)
    {
        return failure("resources.packs entries need an id and a version "
                       "such as \"1.0\"");
    }
    requirement.version = *minimum;
    return requirement;
}

// -----------------------------------------------------------------------------
//! Reads @c resources: the pack of the package and those that it needs.
static Result<void> readResources(ConfigNode const& p_node,
                                  PluginPackage& p_package)
{
    std::string directory;
    ROBOTIK_TRY(
        p_node.read("resources", { { "directory", directory }, "packs" }));
    ROBOTIK_TRY_ASSIGN(p_package.packs, readEach(p_node.at("packs"), readPack));
    if (directory.empty())
    {
        return success();
    }
    std::filesystem::path const folder = p_package.root / directory;
    if (!relativeName(directory) || !pathInsideRoot(p_package.root, folder))
    {
        return failure("resources.directory must stay inside the package");
    }
    // Canonical, like the root of the packs it holds.
    p_package.resources = canonicalPath(folder);
    return success();
}

// -----------------------------------------------------------------------------
//! Writes the numbers of a list, at most those of @p p_out; an item that is
//! no number leaves its place as it is. False when it is no list.
static bool readNumbers(ConfigNode const& p_node, std::span<float> p_out)
{
    std::size_t index = 0;
    for (ConfigNode const& item : p_node.items())
    {
        if (index < p_out.size())
        {
            p_out[index] =
                static_cast<float>(item.asNumber().value_or(p_out[index]));
            ++index;
        }
    }
    return p_node.isSequence();
}

// -----------------------------------------------------------------------------
//! Reads @c host: what the package asks of the program that shows it.
static Result<void> readHost(ConfigNode const& p_node, PluginPackage& p_package)
{
    std::string clock;
    ROBOTIK_TRY(p_node.read(
        "host",
        { { "graphics", p_package.graphics }, { "clock", clock }, "view" }));
    p_package.owns_clock = clock == "plugin";
    p_package.has_view = p_node.has("view");
    ConfigNode const& view = p_node.at("view");
    ROBOTIK_TRY(view.read("host.view",
                          { "eye",
                            "target",
                            "distance",
                            "clip",
                            { "floor", p_package.floor },
                            "background" }));
    readNumbers(view.at("eye"), p_package.eye);
    readNumbers(view.at("target"), p_package.target);
    readNumbers(view.at("distance"), p_package.distance);
    readNumbers(view.at("clip"), p_package.clip);
    p_package.has_background =
        readNumbers(view.at("background"), p_package.background);
    return success();
}

// -----------------------------------------------------------------------------
//! Reads a plugin.yaml. A key that no section knows stops the load: a typo
//! would silently drop a scenario, a pack or a library.
//! @param p_node The manifest.
//! @param p_folder Its folder, as it was found.
static Result<PluginPackage> readPackage(ConfigNode const& p_node,
                                         std::filesystem::path const& p_folder)
{
    ROBOTIK_TRY(p_node.read("plugin.yaml",
                            { "plugin",
                              "library",
                              "resources",
                              "dependencies",
                              "host",
                              "scenarios",
                              "experiments" }));
    PluginPackage package;
    package.root = canonicalPath(p_folder);
    ROBOTIK_TRY(readIdentity(p_node.at("plugin"), package));

    // No library: a package of scenarios only.
    if (p_node.has("library"))
    {
        std::string library;
        ROBOTIK_TRY(p_node.at("library").read("library",
                                              { { "entrypoint", library } }));
        if (!libraryName(library))
        {
            return failure("library.entrypoint must be a file name ending in "
                           ".so");
        }
        package.library = resolveLibrary(p_folder, os::getLibraryName(library));
    }
    ROBOTIK_TRY(readResources(p_node.at("resources"), package));
    ROBOTIK_TRY(p_node.at("dependencies")
                    .read("dependencies",
                          { { "plugins", package.plugins },
                            { "system", package.system, each(readLibrary) },
                            { "thirdparties",
                              package.thirdparties,
                              each(readLibrary) } }));
    ROBOTIK_TRY(readHost(p_node.at("host"), package));
    ROBOTIK_TRY_ASSIGN(package.scenarios,
                       readEntries(p_node, "scenarios", package));
    ROBOTIK_TRY_ASSIGN(package.experiments,
                       readEntries(p_node, "experiments", package));
    if (package.scenarios.empty())
    {
        return failure("no scenario file");
    }
    return package;
}

// -----------------------------------------------------------------------------
void PluginCatalog::scan(std::filesystem::path const& p_extra)
{
    std::vector<std::filesystem::path> roots;
    if (!p_extra.empty())
    {
        roots.push_back(p_extra);
    }
    if (char const* env = std::getenv("ROBOTIK_PLUGINS"); env != nullptr)
    {
        std::string_view paths(env);
        while (!paths.empty())
        {
            std::size_t const colon = paths.find(':');
            if (std::string_view const item = paths.substr(0, colon);
                !item.empty())
            {
                roots.emplace_back(item);
            }
            paths = colon == std::string_view::npos ? std::string_view{}
                                                    : paths.substr(colon + 1U);
        }
    }
    // Build tree (build/robotik-run, build/plugins) and install prefix
    // (bin/, lib/robotik/plugins).
    if (std::filesystem::path const exe = os::getExecutableDirectory();
        !exe.empty())
    {
        roots.push_back(exe / "plugins");
        roots.push_back(exe.parent_path() / "lib" / "robotik" / "plugins");
    }
    scan(roots);
}

// -----------------------------------------------------------------------------
PluginPackage const* PluginCatalog::add(std::filesystem::path const& p_scenario)
{
    std::filesystem::path directory = canonicalPath(p_scenario).parent_path();
    for (int hop = 0; hop < 3 && !directory.empty(); ++hop)
    {
        std::error_code error;
        if (std::filesystem::is_regular_file(directory / "plugin.yaml", error))
        {
            loadPackage(directory);
            return findScenario(p_scenario);
        }
        directory = directory.parent_path();
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
void PluginCatalog::scan(std::vector<std::filesystem::path> const& p_roots)
{
    m_packages.clear();
    m_errors.clear();
    m_roots_seen.clear();
    for (std::filesystem::path const& root : p_roots)
    {
        consider(root);
    }
}

// -----------------------------------------------------------------------------
PluginPackage const* PluginCatalog::findPackage(std::string_view p_id) const
{
    auto const found = std::ranges::find(m_packages, p_id, &PluginPackage::id);
    return found == m_packages.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
PluginPackage const*
PluginCatalog::findScenario(std::filesystem::path const& p_scenario) const
{
    auto const found =
        std::ranges::find_if(m_packages,
                             [&](PluginPackage const& p_package)
                             { return scenarioOf(p_package, p_scenario); });
    return found == m_packages.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
PluginMatch
PluginCatalog::matchScenario(std::filesystem::path const& p_scenario) const
{
    if (PluginPackage const* exact = findScenario(p_scenario))
    {
        return { exact, scenarioOf(*exact, p_scenario) };
    }
    std::string const stem = roleStem(p_scenario);
    if (stem.empty())
    {
        return {};
    }
    PluginMatch found;
    int matches = 0;
    for (PluginPackage const& package : m_packages)
    {
        for (PluginScenario const& scenario : package.scenarios)
        {
            if (scenario.id == stem)
            {
                found = { &package, &scenario };
                ++matches;
            }
        }
    }
    return matches == 1 ? found : PluginMatch{};
}

// -----------------------------------------------------------------------------
PluginScenario const*
PluginCatalog::scenarioOf(PluginPackage const& p_package,
                          std::filesystem::path const& p_scenario) const
{
    auto const found = std::ranges::find(p_package.scenarios,
                                         canonicalPath(p_scenario),
                                         &PluginScenario::canonical);
    return found == p_package.scenarios.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
void PluginCatalog::consider(std::filesystem::path const& p_directory)
{
    std::error_code error;
    if (!std::filesystem::is_directory(p_directory, error))
    {
        return;
    }
    if (std::filesystem::is_regular_file(p_directory / "plugin.yaml", error))
    {
        loadPackage(p_directory);
        return;
    }
    std::filesystem::directory_iterator cursor(p_directory, error);
    if (error)
    {
        return;
    }
    for (; cursor != std::filesystem::directory_iterator();
         cursor.increment(error))
    {
        if (error)
        {
            break;
        }
        std::filesystem::path const child = cursor->path();
        if (std::filesystem::is_directory(child, error) &&
            std::filesystem::is_regular_file(child / "plugin.yaml", error))
        {
            loadPackage(child);
        }
    }
}

// -----------------------------------------------------------------------------
void PluginCatalog::loadPackage(std::filesystem::path const& p_root)
{
    std::filesystem::path const root = canonicalPath(p_root);
    if (std::ranges::find(m_roots_seen, root) != m_roots_seen.end())
    {
        return;
    }
    std::filesystem::path const manifest = p_root / "plugin.yaml";
    Result<ConfigNode> const parsed = ConfigNode::load(manifest);
    if (!parsed)
    {
        m_errors.push_back(parsed.error());
        return;
    }
    Result<PluginPackage> package =
        within(manifest.string(), readPackage(parsed.value(), p_root));
    if (!package)
    {
        m_errors.push_back(package.error());
        return;
    }
    m_roots_seen.push_back(root);
    m_packages.push_back(package.take());
}

// -----------------------------------------------------------------------------
ViewFraming framingOf(PluginPackage const* p_package)
{
    ViewFraming framing;
    if (p_package == nullptr || !p_package->has_view)
    {
        return framing;
    }
    auto point = [](float const (&p_xyz)[3])
    { return Vector3m(Length(p_xyz[0]), Length(p_xyz[1]), Length(p_xyz[2])); };
    framing.eye = point(p_package->eye);
    framing.target = point(p_package->target);
    framing.closest = Length(p_package->distance[0]);
    framing.farthest = Length(p_package->distance[1]);
    framing.near_plane = Length(p_package->clip[0]);
    framing.far_plane = Length(p_package->clip[1]);
    if (p_package->has_background)
    {
        framing.background = std::array<float, 3>{ p_package->background[0],
                                                   p_package->background[1],
                                                   p_package->background[2] };
    }
    framing.floor = p_package->floor;
    return framing;
}

} // namespace robotik
