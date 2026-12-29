// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ColorDetector.hpp"

#include <algorithm>
#include <cmath>

#define COLOR_MAX_HUE_DISTANCE 15.0F
#define COLOR_MIN_SATURATION 0.45F
#define COLOR_MIN_VALUE 0.15F
#define COLOR_MIN_PIXELS 20

// RGB [0,1] to HSV for hue-based segmentation.

//! Colour, colour strength and brightness of one pixel, called hue, saturation
//! and value.
struct Hsv
{
    float hue;
    float saturation;
    float value;
};

// -----------------------------------------------------------------------------
//! Convert a red-green-blue pixel to its colour, colour strength and
//! brightness: hue, saturation and value.
static Hsv hsv(float p_r, float p_g, float p_b)
{
    float const high = std::max({ p_r, p_g, p_b });
    float const low = std::min({ p_r, p_g, p_b });
    float const range = high - low;
    Hsv result{ 0.0F, high > 0.0F ? range / high : 0.0F, high };
    if (range <= 0.0F)
    {
        return result;
    }
    // high is one of the three channels: the largest wins.
    if (p_r >= p_g && p_r >= p_b)
    {
        result.hue = 60.0F * std::fmod((p_g - p_b) / range + 6.0F, 6.0F);
    }
    else if (p_g >= p_b)
    {
        result.hue = 60.0F * ((p_b - p_r) / range + 2.0F);
    }
    else
    {
        result.hue = 60.0F * ((p_r - p_g) / range + 4.0F);
    }
    return result;
}

// -----------------------------------------------------------------------------
//! Shortest distance between two hues on the color wheel.
static float hueDistance(float p_a, float p_b)
{
    float const distance = std::abs(p_a - p_b);
    return std::min(distance, 360.0F - distance);
}

// -----------------------------------------------------------------------------
//! Clear before queuing so two neighbours never schedule the same pixel.
void ColorDetector::visit(std::uint32_t p_next)
{
    if (m_mask[p_next] != 0)
    {
        m_mask[p_next] = 0;
        m_stack.push_back(p_next);
    }
}

// -----------------------------------------------------------------------------
//! Flood the four-connected component and accumulate its image moments.
std::uint32_t ColorDetector::consumeRegion(std::uint32_t p_seed,
                                           std::uint32_t p_width,
                                           std::uint32_t p_height,
                                           std::uint32_t p_best_pixels,
                                           robotik::Detection& p_region)
{
    int x0 = static_cast<int>(p_width);
    int y0 = static_cast<int>(p_height);
    int x1 = -1;
    int y1 = -1;
    double sum_x = 0.0;
    double sum_y = 0.0;
    std::uint32_t pixels = 0;
    m_mask[p_seed] = 0;
    m_stack.assign(1, p_seed);
    while (!m_stack.empty())
    {
        std::uint32_t const at = m_stack.back();
        m_stack.pop_back();
        int const x = static_cast<int>(at % p_width);
        int const y = static_cast<int>(at / p_width);
        x0 = std::min(x0, x);
        x1 = std::max(x1, x);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y);
        sum_x += x;
        sum_y += y;
        ++pixels;
        if (x > 0)
        {
            visit(at - 1U);
        }
        if (x + 1 < static_cast<int>(p_width))
        {
            visit(at + 1U);
        }
        if (y > 0)
        {
            visit(at - p_width);
        }
        if (y + 1 < static_cast<int>(p_height))
        {
            visit(at + p_width);
        }
    }

    // Preserve the first component on ties and skip work for smaller ones.
    if (pixels <= p_best_pixels)
    {
        return p_best_pixels;
    }
    // Confidence is the fraction of the inclusive box covered by this colour.
    p_region.box = { x0, y0, x1, y1 };
    p_region.center = { static_cast<float>(sum_x / pixels),
                        static_cast<float>(sum_y / pixels) };
    int const area = (x1 - x0 + 1) * (y1 - y0 + 1);
    p_region.confidence = static_cast<float>(pixels) / static_cast<float>(area);
    return pixels;
}

// -----------------------------------------------------------------------------
void ColorDetector::detect(robotik::CameraFrame const& p_frame,
                           robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.getFormat() != robotik::PixelFormat::RGB8 || image.isEmpty())
    {
        return;
    }
    std::uint32_t const width = image.getWidth();
    std::uint32_t const height = image.getHeight();
    std::uint32_t const count = width * height;
    m_mask.resize(count);

    for (Target const& target : m_targets)
    {
        // Build a binary mask for pixels matching the registered object colour.
        Hsv const want = hsv(target.color[0], target.color[1], target.color[2]);
        image.forEachPixel<robotik::Rgb8>(
            [&](std::uint32_t p_x, std::uint32_t p_y, robotik::Rgb8 const& p_rgb)
            {
                Hsv const have = hsv(p_rgb.red / 255.0F,
                                     p_rgb.green / 255.0F,
                                     p_rgb.blue / 255.0F);
                m_mask[p_y * width + p_x] =
                    have.value >= COLOR_MIN_VALUE &&
                    have.saturation >= COLOR_MIN_SATURATION &&
                    hueDistance(have.hue, want.hue) <= COLOR_MAX_HUE_DISTANCE;
            });

        // Largest connected component → bounding box + image-space centre.
        robotik::Detection best;
        std::uint32_t best_pixels = 0;
        for (std::uint32_t seed = 0; seed < count; ++seed)
        {
            if (m_mask[seed] == 0)
            {
                continue;
            }
            best_pixels = consumeRegion(seed, width, height, best_pixels, best);
        }
        if (best_pixels < COLOR_MIN_PIXELS)
        {
            continue;
        }
        best.label = target.label;
        p_detections.items.push_back(std::move(best));
    }
}
