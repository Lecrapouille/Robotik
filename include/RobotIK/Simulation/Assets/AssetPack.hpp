// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file AssetPack.hpp
//! Describes a folder of reusable robot models, tools and objects. Its
//! pack.yaml file lists their names, versions and licenses, and the robot
//! files (@c x.robot.yaml) that equip a model for the worlds.
//!
//! An *asset* is such a reusable file; a *pack* is the folder that groups them
//! with a version and a license; @c pack.yaml is its *manifest* (see
//! doc/reference/glossary.md). A model is named by the pack id and its key:
//! @c robotik.tools.vacuum. Nobody outside the pack builds a path to its
//! files, so the pack can be moved or updated alone. A robot file is named
//! the same way: @c robotik.robots.generic.arm6.arm_6axis. Example:
//! data/packs/robotik.robots.generic.arm6/pack.yaml.
//!
//! @par Contract
//! - Promises: @c loadAssetPack returns a @c Result; the message names the
//!   @c pack.yaml and the field to fix.
//! - Expects: the files of the pack stay inside its folder.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Common/Version.hpp"

#include <filesystem>
#include <map>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Manifest of one asset pack.
//!
//! Usually loaded by an @ref AssetResolver, which scans every pack folder.
//! Load it yourself only to inspect one pack.
//!
//! # data/packs/robotik.tools/pack.yaml
//! @code
//! id: robotik.tools
//! version: 1.0.0
//! license: your license here
//! source: https://your.website.here
//! description: "Tools for RobotIK: vacuum, gripper, ..."
//! models:
//!   vacuum: tool_vacuum.urdf
//!   gripper: tool_gripper.urdf
//! robots:                     # optional: robot files (x.robot.yaml)
//!   - vacuum_arm.robot.yaml
//! @endcode
//!
//! @code
//! auto const pack =
//!     robotik::loadAssetPack("data/packs/robotik.tools/pack.yaml");
//! // tool_vacuum.urdf:
//! std::filesystem::path urdf = robotik::findModel(pack, "vacuum");
//! if (!robotik::isLicenseVerified(pack))
//!     std::cerr << pack.id << ": license not checked\n";
//! @endcode
// ****************************************************************************
struct AssetPack
{
    //! Folder holding @c pack.yaml.
    std::filesystem::path root;
    //! Pack id, the prefix of its model names (e.g. @c robotik.tools).
    std::string id;
    //! Version of the pack, checked against what a world requires.
    Version version;
    //! SPDX expression, or @c NOASSERTION when nobody checked the license.
    std::string license;
    //! Where the assets come from (URL), for the credits.
    std::string source;
    //! Free text shown in the credits.
    std::string description;
    //! Model key to its file, relative to @ref root.
    std::map<std::string, std::filesystem::path, std::less<>> models;
    //! Robot name to the @c x.robot.yaml file that holds it, relative to
    //! @ref root. One file may hold several robots.
    std::map<std::string, std::filesystem::path, std::less<>> robots;
    //! Name of the ROS package that the files of this pack come from, or
    //! empty. A robot file that writes @c package://<name>/... finds its
    //! files in this pack (see AssetResolver::resolveFile).
    std::string ros_package;
};

// ----------------------------------------------------------------------------
//! Reads a pack manifest.
//! @param p_manifest Path of a @c pack.yaml.
//! @return The pack, with absolute paths; fails when a required field is
//!   missing, or a model or robot file does not exist or leaves the pack
//!   folder.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<AssetPack> loadAssetPack(std::filesystem::path const& p_manifest);

// ----------------------------------------------------------------------------
//! Tells whether somebody wrote down the license of the assets: the credits
//! warn about a pack whose license nobody checked.
//! @param p_pack Pack to inspect.
//! @return False when the license is empty or @c NOASSERTION.
// ----------------------------------------------------------------------------
[[nodiscard]] bool isLicenseVerified(AssetPack const& p_pack);

// ----------------------------------------------------------------------------
//! Gives the file of one model of a pack.
//! @param p_pack Pack that owns the model.
//! @param p_key Model key in the pack (e.g. @c vacuum, not the full name).
//! @return Absolute file of the model, or empty when the pack has none.
// ----------------------------------------------------------------------------
[[nodiscard]] std::filesystem::path findModel(AssetPack const& p_pack,
                                              std::string const& p_key);

// ----------------------------------------------------------------------------
//! Gives the robot file (@c x.robot.yaml) that holds one robot of a pack.
//! @param p_pack Pack that owns the robot file.
//! @param p_key Robot name in the pack (e.g. @c arm_6axis).
//! @return Absolute robot file, or empty when the pack has none.
// ----------------------------------------------------------------------------
[[nodiscard]] std::filesystem::path findRobot(AssetPack const& p_pack,
                                              std::string const& p_key);

} // namespace robotik
