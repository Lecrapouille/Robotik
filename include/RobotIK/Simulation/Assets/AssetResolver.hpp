// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file AssetResolver.hpp
//! Finds the file of a robot model from its name, regardless of the current
//! folder.
//!
//! Packs are found under search roots, in this order:
//! @li each directory of @c ROBOTIK_DATA (colon separated);
//! @li @c data/packs next to the build folder of the running executable;
//! @li @c share/robotik/packs of the install prefix of the executable;
//! @li the @c data folder of each plugin package, added by the host.
//!
//! A root is either a pack (it holds @c pack.yaml) or a folder of packs. The
//! first pack found for an id wins; a later pack with the same id and another
//! version is reported as a conflict.
//!
//! @code
//! robotik::AssetResolver assets = robotik::AssetResolver::standard();
//! auto const urdf = assets.resolveModel("robotik.tools.vacuum");
//! if (urdf)
//!     load(urdf.value());
//! @endcode
//!
//! @par Contract
//! - Promises: @c resolveModel and @c resolve return a @c Result: an unknown
//!   id or a missing file is a message that lists where it looked.
//! - Expects: pack ids are unique; the first pack found for an id wins.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Assets/AssetPack.hpp"

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Catalog of the asset packs visible to a run.
//!
//! A world normally names models by id, such as @c robotik.robots.generic.arm6.robot_6axis.
//! This avoids machine-specific paths and copies between plugins. The resolver
//! searches the standard and host-provided folders. It checks that a required
//! version has the same major number and is recent enough. A missing package or
//! unknown id returns an error message. A reference containing @c / or ending
//! in @c .urdf is instead treated as a path relative to the naming file.
//!
//! @code
//! robotik::AssetResolver assets = robotik::AssetResolver::standard();
//! assets.addRoot("demos/PickAndPlace/data");
//! for (std::string const& error : assets.getErrors())
//!     std::cerr << error << '\n';
//! auto urdf = assets.resolve("robotik.robots.abb.irb2400", scenario_folder);
//! @endcode
// ****************************************************************************
class AssetResolver
{
public:

    // -------------------------------------------------------------------------
    //! @return A resolver over the default roots (see the file description):
    //!   what a host builds first, before it adds the folders of its
    //!   plugins.
    // -------------------------------------------------------------------------
    [[nodiscard]] static AssetResolver standard();

    // -------------------------------------------------------------------------
    //! Gives the file named by a field of a world file. A reference holding
    //! a slash or ending in @c .urdf is a path; anything else is a model
    //! id (see @ref resolveModel).
    //! @param p_reference Path or model id written in the YAML.
    //! @param p_base Folder a relative path starts from.
    //! @return The file; fails when a model id is unknown.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::filesystem::path>
    resolve(std::string const& p_reference,
            std::filesystem::path const& p_base) const;

    // -------------------------------------------------------------------------
    //! Gives the file of a model. The longest pack id prefixing @p_id wins,
    //! so @c robotik.robots.abb.irb2400 picks the pack
    //! @c robotik.robots.abb over @c robotik.robots.
    //! @param p_id Model id, @c <pack-id>.<key>.
    //! @return Absolute file of the model; fails when no pack provides it.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::filesystem::path>
    resolveModel(std::string_view p_id) const;

    // -------------------------------------------------------------------------
    //! Gives the robot file (@c x.robot.yaml) that holds a robot named by
    //! @c use: in a world or in another robot file. The pack is chosen as
    //! in @ref resolveModel; the robot name is the part after the pack id.
    //! @param p_id Robot id, @c <pack-id>.<name> (e.g.
    //!   @c robotik.robots.generic.arm6.arm_6axis).
    //! @return Absolute robot file; fails when no pack provides it.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::filesystem::path>
    resolveRobot(std::string_view p_id) const;

    // -------------------------------------------------------------------------
    //! Where a file named inside a robot file (a mesh, a texture) is read
    //! from: the folder of that file, and the root of its plugin.
    // -------------------------------------------------------------------------
    struct FileContext
    {
        //! Folder of the file that names the file to find.
        std::filesystem::path from;
        //! Root of the plugin (folder of plugin.yaml); empty outside one.
        std::filesystem::path plugin;
    };

    // -------------------------------------------------------------------------
    //! Gives the file that a robot file names, with or without a scheme:
    //! @li @c meshes/arm.stl: relative to @c from; an absolute path as it is;
    //! @li @c file://... : the same, without the prefix;
    //! @li @c asset://<pack-id>/<path>: a file of an asset pack;
    //! @li @c package://<name>/<path>: the ROS form. A pack whose
    //!   @c ros_package (or id) is @c <name> first; then @c <name>/<path> next
    //!   to @c from and one folder up, then @c <path> next to @c from and one
    //!   folder up (a ROS package: @c name/urdf/x.urdf names
    //!   @c name/meshes/y.stl);
    //! @li @c plugin://<path>: from the root of the plugin;
    //! @li @c user://<path>: from @ref getUserFolder.
    //!
    //! At load, never in the control cycle.
    //! @return The file, which exists; fails with the places tried, or for
    //!   an unknown scheme.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::filesystem::path>
    resolveFile(std::string_view p_name, FileContext const& p_context) const;

    // -------------------------------------------------------------------------
    //! Gives a robot file (URDF) whose meshes and textures are absolute
    //! paths, found by @ref resolveFile. The physics, the kinematics and the
    //! view then read the same files without knowing any scheme.
    //!
    //! When a path changes, the file is copied with the new paths into
    //! @c robotik-models of the temporary folder (one file per content);
    //! otherwise @p_urdf is returned as it is. At load only.
    //! @param p_urdf The robot file.
    //! @param p_plugin Root of its plugin, for @c plugin:// (may be empty).
    //! @return The file to read; fails, naming the link, when a mesh or a
    //!   texture is not found.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<std::filesystem::path>
    prepareModel(std::filesystem::path const& p_urdf,
                 std::filesystem::path const& p_plugin = {}) const;

    // -------------------------------------------------------------------------
    //! @return The folder of @c user:// : @c $XDG_DATA_HOME/robotik, else
    //!   @c ~/.local/share/robotik. A place to write (taught points, reports);
    //!   a scenario must not need it to run, or it runs on one machine only.
    // -------------------------------------------------------------------------
    [[nodiscard]] static std::filesystem::path getUserFolder();

    // -------------------------------------------------------------------------
    //! Loads the pack at a root, or every pack one level below it. A
    //! manifest that cannot be read is kept in @ref getErrors, not thrown:
    //! one bad pack does not stop the others.
    //! @param p_root A pack folder or a folder of packs.
    // -------------------------------------------------------------------------
    void addRoot(std::filesystem::path const& p_root);

    // -------------------------------------------------------------------------
    //! Finds a pack by its id.
    //! @param p_id Pack id (e.g. @c robotik.tools).
    //! @return The pack, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] AssetPack const* find(std::string_view p_id) const;

    // -------------------------------------------------------------------------
    //! Finds a pack whose version a package accepts: the same major
    //! version, not older than @p_minimum.
    //! @param p_id Pack id.
    //! @param p_minimum Oldest version accepted (same major version).
    //! @param p_why Receives the reason of a refusal.
    //! @return The pack, or null when it is missing or its version does not
    //!   fit (then @p_why says why).
    // -------------------------------------------------------------------------
    [[nodiscard]] AssetPack const* findCompatible(std::string_view p_id,
                                                  Version const& p_minimum,
                                                  std::string& p_why) const;

    // -------------------------------------------------------------------------
    //! @return Every pack found, in search order: the credits list them.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<AssetPack> const& getPacks() const
    {
        return m_packs;
    }

    // -------------------------------------------------------------------------
    //! @return The manifest errors and version conflicts met while scanning:
    //!   a host prints them at start.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> const& getErrors() const
    {
        return m_errors;
    }

    // -------------------------------------------------------------------------
    //! @return The default roots that exist on this machine, in search
    //!   order.
    // -------------------------------------------------------------------------
    [[nodiscard]] static std::vector<std::filesystem::path> getStandardRoots();

private:

    // -------------------------------------------------------------------------
    //! Loads one pack and checks it against the packs already known.
    // -------------------------------------------------------------------------
    void addPack(std::filesystem::path const& p_root);

    // -------------------------------------------------------------------------
    //! Finds the pack with the longest id prefixing @p_id.
    //! @return The pack, or a message naming @p_what and the scan errors.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<AssetPack const*> findOwner(std::string_view p_id,
                                                     char const* p_what) const;

    //! Packs found, in search order.
    std::vector<AssetPack> m_packs;
    //! Errors met while scanning.
    std::vector<std::string> m_errors;
};

} // namespace robotik
