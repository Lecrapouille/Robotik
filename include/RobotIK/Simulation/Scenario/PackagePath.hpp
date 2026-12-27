// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PackagePath.hpp
//! Finds files named by a plugin package while keeping their resolved paths
//! inside that package.
//!
//! World, scenario and experiment files can name other files, including robot
//! models and saved paths. Resolve these names from the folder containing @c
//! plugin.yaml, even if the referring file is in a subfolder:
//!
//! @code
//! # doc/tutorials/HelloWorld/experiments/hello.experiment.yaml
//! cases:
//!   - { id: wave, scenario: scenarios/wave.scenario.yaml }
//! @endcode
//!
//! A name may hold @c .. and cross symbolic links, but the real file (the
//! canonical path) must be inside the package; an absolute name is refused.
//! A package is a closed folder; it can be moved or installed as a whole.
//!
//! @par Contract
//! - Promises: @c packageFile returns a @c Result — a path that leaves the
//!   package, or an absolute path, is refused with a message.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <filesystem>
#include <string>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Finds the package that holds a file.
//!
//! @code
//! packageRoot("doc/tutorials/HelloWorld/scenarios/wave.scenario.yaml");
//! // -> doc/tutorials/HelloWorld
//! @endcode
//!
//! @param p_file Any file of the package.
//! @return Folder holding @c plugin.yaml: the folder of @p_file or one of
//!   its parents.
//!   Fails when @p_file is in no package.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::filesystem::path>
packageRoot(std::filesystem::path const& p_file);

// ----------------------------------------------------------------------------
//! Resolves a file name written in a YAML file of the package.
//!
//! @code
//! auto root = packageRoot(scenario_file);
//! if (root)
//!     auto world = packageFile(root.value(), "worlds/arm.world.yaml");
//! @endcode
//!
//! @param p_root Package root, as given by @ref packageRoot.
//! @param p_name Name relative to @p_root.
//! @return Canonical path of @p_root / @p_name, or empty when @p_name is
//!   empty.
//!   Fails when @p_name is absolute, or when its canonical path is not
//!   inside the canonical @p_root.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::filesystem::path>
packageFile(std::filesystem::path const& p_root, std::string const& p_name);

// ----------------------------------------------------------------------------
//! The same for a key of a YAML file (@ref ConfigNode::Key):
//! @c { "world", spec.world, fileOf(root) }.
//! @param p_root Package root; it must outlive the function returned.
//! @return A function that resolves the file name of a node.
// ----------------------------------------------------------------------------
[[nodiscard]] inline auto fileOf(std::filesystem::path const& p_root)
{
    return [&p_root](auto const& p_node)
    { return packageFile(p_root, p_node.scalar()); };
}

} // namespace robotik
