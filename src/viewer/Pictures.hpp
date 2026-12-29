// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Pictures.hpp
//! Turns the pixels read back from the GPU into a RobotIK image. Private to
//! the Viewer layer (RenderedScene and Mosaic).
//!
//! @par Contract
//! - Expects: RGBA8 pixels, the top row first, as Compages reads them.
//! - Errors: fewer pixels than the size says is a message.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @return The RGB8 image of @p_rgba (the alpha goes), or why it is too
//!   small for @p_width x @p_height.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Result<Image>
pictureOf(std::vector<std::byte> const& p_rgba,
          std::uint32_t p_width,
          std::uint32_t p_height)
{
    if (p_rgba.size() < std::size_t(p_width) * p_height * 4U)
    {
        return failure("RobotIK view: the picture read back is too small");
    }
    Image picture;
    picture.resize(p_width, p_height, PixelFormat::RGB8);
    for (std::uint32_t y = 0; y < p_height; ++y)
    {
        auto* row = picture.getRow<std::uint8_t>(y);
        std::byte const* from = p_rgba.data() + std::size_t(y) * p_width * 4U;
        for (std::uint32_t x = 0; x < p_width; ++x)
        {
            row[3U * x] = std::to_integer<std::uint8_t>(from[4U * x]);
            row[3U * x + 1U] = std::to_integer<std::uint8_t>(from[4U * x + 1U]);
            row[3U * x + 2U] = std::to_integer<std::uint8_t>(from[4U * x + 2U]);
        }
    }
    return picture;
}

} // namespace robotik
