// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

//! @file PlanarMotion.hpp
//! Convert a world velocity to a holonomic drive command.
//! @par Contract
//! Positive yaw rotates the forward axis towards world +Y.

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cmath>

namespace demo_motion
{

// -----------------------------------------------------------------------------
//! Rotate world speeds (m/s) by minus yaw. Turn rate (rad/s) is unchanged.
inline robotik::PlanarVelocity inBase(robotik::Radians p_yaw,
                                      double p_vx,
                                      double p_vy,
                                      double p_turn)
{
    double const c = std::cos(p_yaw.value());
    double const s = std::sin(p_yaw.value());
    return { robotik::LinearVelocity(c * p_vx + s * p_vy),
             robotik::LinearVelocity(-s * p_vx + c * p_vy),
             robotik::AngularVelocity(p_turn) };
}

} // namespace demo_motion
