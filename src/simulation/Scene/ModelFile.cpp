// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ModelFile.hpp"

#include <fstream>
#include <functional>
#include <string>
#include <unistd.h>

namespace robotik
{

// -----------------------------------------------------------------------------
std::filesystem::path modelFile(Robot::Model const& p_model)
{
    if (!p_model.urdf.empty())
    {
        return p_model.urdf;
    }
    std::filesystem::path const folder = std::filesystem::temp_directory_path();
    std::string const name =
        "robotik-model-" +
        std::to_string(std::hash<std::string>{}(p_model.urdf_text));
    std::filesystem::path const file = folder / (name + ".urdf");
    if (!std::filesystem::exists(file))
    {
        // Another process may write it too: same text, atomic rename.
        std::filesystem::path const draft =
            folder / (name + "." + std::to_string(::getpid()) + ".urdf");
        std::ofstream(draft) << p_model.urdf_text;
        std::filesystem::rename(draft, file);
    }
    return file;
}

} // namespace robotik
