// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "CupColours.hpp"

#include "RobotIK/Robot/Sensors/Image.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

//! Part of the box kept on each side: the middle 60 %.
static constexpr double MARGIN = 0.2;

// -----------------------------------------------------------------------------
//! Distance between two hues on the circle, in degrees, in [0, 180].
static double hueDistance(double p_a, double p_b)
{
    return std::abs(std::remainder(p_a - p_b, 360.0));
}

// -----------------------------------------------------------------------------
CupColours::CupColours(std::vector<Colour> p_colours)
    : CupColours(std::move(p_colours), Settings{})
{
}

// -----------------------------------------------------------------------------
CupColours::CupColours(std::vector<Colour> p_colours, Settings p_settings)
    : m_colours(std::move(p_colours)), m_settings(std::move(p_settings))
{
}

// -----------------------------------------------------------------------------
double CupColours::hueOf(double p_red, double p_green, double p_blue)
{
    double const high = std::max({ p_red, p_green, p_blue });
    double const low = std::min({ p_red, p_green, p_blue });
    double const range = high - low;
    if (range <= 0.0)
    {
        return 0.0;
    }
    double hue = 0.0;
    if (p_red >= p_green && p_red >= p_blue)
    {
        hue = std::fmod((p_green - p_blue) / range, 6.0);
    }
    else if (p_green >= p_blue)
    {
        hue = (p_blue - p_red) / range + 2.0;
    }
    else
    {
        hue = (p_red - p_green) / range + 4.0;
    }
    hue *= 60.0;
    return hue < 0.0 ? hue + 360.0 : hue;
}

// -----------------------------------------------------------------------------
double CupColours::glazeHue(robotik::Image const& p_image,
                            std::array<int, 4> const& p_box) const
{
    int const step = p_image.getFormat() == robotik::PixelFormat::RGBA8 ? 4 : 3;
    int const w = p_box[2] - p_box[0];
    int const h = p_box[3] - p_box[1];
    int const x0 = p_box[0] + int(MARGIN * w);
    int const x1 = p_box[2] - int(MARGIN * w);
    int const y0 = p_box[1] + int(MARGIN * h);
    int const y1 = p_box[3] - int(MARGIN * h);
    double sx = 0.0;
    double sy = 0.0;
    int kept = 0;
    int total = 0;
    for (int y = std::max(y0, 0);
         y <= std::min(y1, int(p_image.getHeight()) - 1);
         ++y)
    {
        std::uint8_t const* row =
            p_image.getRow<std::uint8_t>(std::uint32_t(y));
        for (int x = std::max(x0, 0);
             x <= std::min(x1, int(p_image.getWidth()) - 1);
             ++x)
        {
            ++total;
            double const r = row[x * step] / 255.0;
            double const g = row[x * step + 1] / 255.0;
            double const b = row[x * step + 2] / 255.0;
            double const high = std::max({ r, g, b });
            double const low = std::min({ r, g, b });
            if (high < m_settings.value || high <= 0.0 ||
                (high - low) / high < m_settings.saturation)
            {
                continue;
            }
            double const angle = hueOf(r, g, b) * std::numbers::pi / 180.0;
            sx += std::cos(angle);
            sy += std::sin(angle);
            ++kept;
        }
    }
    if (total == 0 || double(kept) < m_settings.coverage * double(total))
    {
        return -1.0;
    }
    double const hue = std::atan2(sy, sx) * 180.0 / std::numbers::pi;
    return hue < 0.0 ? hue + 360.0 : hue;
}

// -----------------------------------------------------------------------------
void CupColours::detect(robotik::CameraFrame const& p_frame,
                        robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    robotik::PixelFormat const format = image.getFormat();
    if (image.isEmpty() || (format != robotik::PixelFormat::RGB8 &&
                            format != robotik::PixelFormat::RGBA8))
    {
        return;
    }
    for (robotik::Detection& detection : p_detections.items)
    {
        if (detection.label != m_settings.kind)
        {
            continue;
        }
        double const hue = glazeHue(image, detection.box);
        if (hue < 0.0)
        {
            continue;
        }
        Colour const* best = nullptr;
        for (Colour const& colour : m_colours)
        {
            if (hueDistance(hue, colour.hue) <= m_settings.tolerance &&
                (best == nullptr ||
                 hueDistance(hue, colour.hue) < hueDistance(hue, best->hue)))
            {
                best = &colour;
            }
        }
        if (best != nullptr)
        {
            detection.label = best->name;
        }
    }
}
