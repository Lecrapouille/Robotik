// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

// Generated file holding project information
#include "robotik-simulation/project_info.hpp"

// Google Test and Google Mock frameworks
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "RobotIK/Simulation/Assets/AssetResolver.hpp"

#include <filesystem>
#include <optional>
#include <string_view>

using namespace ::testing;

//! Repository file, whether tests run from the root or from tests/.
inline std::filesystem::path repoFile(std::filesystem::path const& p_file)
{
    for (char const* root : { ".", ".." })
    {
        std::filesystem::path const candidate =
            std::filesystem::path(root) / p_file;
        if (std::filesystem::exists(candidate))
        {
            return candidate;
        }
    }
    return p_file;
}

//! Asset packs of the repository: data/packs and the plugins' own (the
//! demos and the tutorial plugin).
inline robotik::AssetResolver const& testAssets()
{
    static robotik::AssetResolver const assets = []()
    {
        robotik::AssetResolver resolver = robotik::AssetResolver::standard();
        for (auto const& entry :
             std::filesystem::directory_iterator(repoFile("demos")))
        {
            resolver.addRoot(entry.path() / "data");
        }
        resolver.addRoot(repoFile("doc/tutorials/HelloWorld/data"));
        return resolver;
    }();
    return assets;
}

//! File of the model @p_id of the repository packs.
inline std::filesystem::path assetFile(std::string_view p_id)
{
    return testAssets().resolveModel(p_id).take();
}

//! Value of a metric or a query, read in condition notation on a
//! simulation (@c "(on canvas easel)"); nothing when it has no value or does
//! not compile. A test shortcut: C++ code asks @c requireQuery(name, args).
template <class Simulation>
std::optional<double> query(Simulation const& p_simulation,
                            std::string_view p_term)
{
    auto const result = p_simulation.evaluate(p_term);
    return result.known ? std::optional<double>(result.value) : std::nullopt;
}
