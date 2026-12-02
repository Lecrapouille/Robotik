// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cmath>
#include <numbers>

// Closed stadium-shaped line on the floor: two straights joined by half
// circles, run counter-clockwise from the start of the lower straight.
struct Track
{
    robotik::Length straight{ 2.0 };
    robotik::Length radius{ 0.8 };
    robotik::Length width{ 0.025 };

    struct Point
    {
        robotik::Length x{ 0.0 };
        robotik::Length y{ 0.0 };
        robotik::Radians heading{ 0.0 };
        // Arc length from the start, in [0, perimeter).
        robotik::Length s{ 0.0 };
    };

    [[nodiscard]] robotik::Length getPerimeter() const
    {
        return 2.0 * straight + 2.0 * std::numbers::pi * radius;
    }

    [[nodiscard]] Point at(robotik::Length p_s) const;
    [[nodiscard]] Point closest(robotik::Length p_x, robotik::Length p_y) const;

    // Signed arc length from @p_from to @p_to, the shorter way round.
    [[nodiscard]] robotik::Length advance(robotik::Length p_from,
                                          robotik::Length p_to) const
    {
        double const period = getPerimeter().value();
        double delta = std::fmod((p_to - p_from).value(), period);
        if (delta > 0.5 * period)
        {
            delta -= period;
        }
        else if (delta < -0.5 * period)
        {
            delta += period;
        }
        return robotik::Length(delta);
    }
};
