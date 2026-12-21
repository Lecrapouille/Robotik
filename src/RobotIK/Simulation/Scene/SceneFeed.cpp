// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

#include "RobotIK/Robot/Sensors/Camera.hpp"

namespace robotik
{

// -----------------------------------------------------------------------------
std::vector<std::string> SceneFeed::findUnseen() const
{
    std::vector<std::string> unseen;
    for (FedCamera const& fed : m_cameras)
    {
        if (fed.camera->getSource() == nullptr)
        {
            unseen.push_back(fed.name);
        }
    }
    return unseen;
}

} // namespace robotik
