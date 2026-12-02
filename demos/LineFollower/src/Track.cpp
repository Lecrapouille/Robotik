// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Track.hpp"

#include <algorithm>

// -----------------------------------------------------------------------------
/// A sample of the numeric arc calculation, returned with its units.
static Track::Point point(double p_x, double p_y, double p_heading, double p_s)
{
    return { robotik::Length(p_x),
             robotik::Length(p_y),
             robotik::Radians(p_heading),
             robotik::Length(p_s) };
}

// -----------------------------------------------------------------------------
Track::Point Track::at(robotik::Length p_s) const
{
    double const period = getPerimeter().value();
    double s = std::fmod(p_s.value(), period);
    if (s < 0.0)
    {
        s += period;
    }
    double const half = 0.5 * straight.value();
    double const arc = std::numbers::pi * radius.value();
    double const pi = std::numbers::pi;

    if (s < straight.value())
    {
        return point(-half + s, -radius.value(), 0.0, s);
    }
    double u = s - straight.value();
    if (u < arc)
    {
        double const phi = -0.5 * pi + u / radius.value();
        return point(half + radius.value() * std::cos(phi),
                     radius.value() * std::sin(phi),
                     phi + 0.5 * pi,
                     s);
    }
    u -= arc;
    if (u < straight.value())
    {
        return point(half - u, radius.value(), pi, s);
    }
    u -= straight.value();
    double const phi = 0.5 * pi + u / radius.value();
    return point(-half + radius.value() * std::cos(phi),
                 radius.value() * std::sin(phi),
                 phi + 0.5 * pi,
                 s);
}

// -----------------------------------------------------------------------------
Track::Point Track::closest(robotik::Length p_x_value,
                            robotik::Length p_y_value) const
{
    double const half = 0.5 * straight.value();
    double const arc = std::numbers::pi * radius.value();
    double const pi = std::numbers::pi;
    double const p_x = p_x_value.value();
    double const p_y = p_y_value.value();

    if (p_x >= half)
    {
        double const phi =
            std::clamp(std::atan2(p_y, p_x - half), -0.5 * pi, 0.5 * pi);
        return at(robotik::Length(straight.value() +
                                  (phi + 0.5 * pi) * radius.value()));
    }
    if (p_x <= -half)
    {
        double phi = std::atan2(p_y, p_x + half);
        if (phi < 0.0)
        {
            phi += 2.0 * pi;
        }
        phi = std::clamp(phi, 0.5 * pi, 1.5 * pi);
        return at(robotik::Length(2.0 * straight.value() + arc +
                                  (phi - 0.5 * pi) * radius.value()));
    }
    if (p_y < 0.0)
    {
        return at(robotik::Length(p_x + half));
    }
    return at(robotik::Length(straight.value() + arc + (half - p_x)));
}
