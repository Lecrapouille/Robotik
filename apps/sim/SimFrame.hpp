// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "Compages/Core/Units.hpp"

struct App;
namespace compages::renderer
{
class RenderTarget;
}
struct Window;

namespace compages::world
{
struct ViewFrame;
}

//! Where a 3D view is drawn on the screen (ImGui pixels, top-left corner and
//! size), and whether the mouse is on it.
struct ViewArea
{
    float x = 0.0F;
    float y = 0.0F;
    float w = 1.0F;
    float h = 1.0F;
    bool hovered = false;
};

//! Input and size of the 3D view drawn into @p p_target at @p p_area: what
//! the camera rig of its world reads. The mouse and the keys count only when
//! the mouse is over the view.
//! @param p_simulated Time the simulation moved since the previous picture
//!   (zero while paused), seen by the routines.
//! @param p_wall Time of the wall clock since the previous picture, seen by
//!   the camera rig.
//! @param p_total Time of the simulation.
compages::world::ViewFrame viewFrame(compages::renderer::RenderTarget const& p_target,
                                     ViewArea const& p_area,
                                     Window const& p_window,
                                     compages::si::Seconds p_simulated,
                                     compages::si::Seconds p_wall,
                                     compages::si::Seconds p_total);

//! The same for the 3D view of the scenario (@c App::view).
compages::world::ViewFrame viewFrame(App const& p_app,
                                     Window const& p_window,
                                     compages::si::Seconds p_simulated,
                                     compages::si::Seconds p_wall,
                                     compages::si::Seconds p_total);
