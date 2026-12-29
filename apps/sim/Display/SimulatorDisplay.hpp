// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/Core/Vector.hpp"

//! The colour behind the 3D views and the previews: the one of the scene.
inline compages::Vector4f viewClearColor()
{
    auto const& rgb = robotik::RenderedScene::BACKGROUND;
    return { rgb[0], rgb[1], rgb[2], 1.0F };
}
