// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "CameraPictures.hpp"

#include "RobotIK/Robot/Sensors/Image.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>

// -----------------------------------------------------------------------------
bool ShownPicture::resize(std::uint32_t p_width, std::uint32_t p_height)
{
    if (p_width == width && p_height == height)
    {
        return width != 0;
    }
    width = 0;
    height = 0;
    auto made = compages::gpu::Texture::create(
        { .format = compages::gpu::PixelFormat::RGB8, .width = p_width, .height = p_height });
    if (!made)
    {
        std::cerr << "Camera picture: " << made.error() << '\n';
        return false;
    }
    color = std::move(made.value());
    width = p_width;
    height = p_height;
    return true;
}

// -----------------------------------------------------------------------------
ShownPicture const& CameraPictures::get(std::size_t p_index)
{
    while (m_frames.size() <= p_index)
    {
        m_frames.push_back(std::make_unique<ShownPicture>());
    }
    return *m_frames[p_index];
}

//! Depth shown as grey: this near (m) is white...
static constexpr float DEPTH_NEAR_M = 0.3F;
//! ... and this far is nearly black; beyond, and no depth, black.
static constexpr float DEPTH_FAR_M = 10.0F;

// -----------------------------------------------------------------------------
bool CameraPictures::show(std::size_t p_index,
                              robotik::CameraFrame const& p_frame,
                              bool p_depth)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.getFormat() != robotik::PixelFormat::RGB8 || image.isEmpty())
    {
        return false;
    }
    robotik::Image const& depth = p_frame.depth;
    bool const show_depth = p_depth && !depth.isEmpty() &&
                            depth.getFormat() == robotik::PixelFormat::Depth32F;
    (void)get(p_index);
    ShownPicture& target = *m_frames[p_index];
    std::uint32_t const width = image.getWidth();
    std::uint32_t const height = image.getHeight();
    bool const same_size = target.width == width && target.height == height;
    if (same_size && target.sequence == p_frame.sequence && target.depth == show_depth)
    {
        return true;
    }
    if (!target.resize(width, height))
    {
        return false;
    }
    // The texture wants the bottom row first.
    std::size_t const stride = std::size_t(width) * 3U;
    m_pixels.resize(stride * height);
    for (std::uint32_t y = 0; y < height; ++y)
    {
        std::byte* out = m_pixels.data() + (height - 1U - y) * stride;
        if (!show_depth)
        {
            std::memcpy(out, image.getRow<std::uint8_t>(y), stride);
            continue;
        }
        float const* metres =
            depth.getRow<float>(y * depth.getHeight() / height);
        for (std::uint32_t x = 0; x < width; ++x)
        {
            float const d = metres[x * depth.getWidth() / width];
            float const t = std::isfinite(d) && d > 0.0F
                                ? 1.0F - std::clamp((d - DEPTH_NEAR_M) / (DEPTH_FAR_M - DEPTH_NEAR_M),
                                                    0.0F, 1.0F)
                                : 0.0F;
            auto const grey = static_cast<std::byte>(std::lround(255.0F * t));
            out[3U * x] = grey;
            out[3U * x + 1U] = grey;
            out[3U * x + 2U] = grey;
        }
    }
    if (!target.color.write(m_pixels))
    {
        return false;
    }
    target.sequence = p_frame.sequence;
    target.depth = show_depth;
    return true;
}
