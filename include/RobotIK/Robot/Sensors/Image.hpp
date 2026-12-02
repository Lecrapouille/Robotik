// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Image.hpp
/// An image in memory: one buffer of pixels, the first pixel at the top left.
///
/// It is the only image type of RobotIK, so detectors do not depend on OpenGL,
/// OpenCV or a camera driver.
///
/// @par Contract
/// - Promises: one packed buffer, rows from top to bottom, no padding.
#pragma once

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace robotik
{

// ****************************************************************************
/// Pixel layouts handled by RobotIK.
// ****************************************************************************
enum class PixelFormat : std::uint8_t
{
    Gray8,    ///< One byte per pixel.
    RGB8,     ///< Three bytes per pixel, R first.
    RGBA8,    ///< Four bytes per pixel.
    Depth32F, ///< One float per pixel: distance along the optical axis (m).
};

// ----------------------------------------------------------------------------
/// Size of one pixel.
/// @param p_format Pixel layout.
/// @return The number of bytes of one pixel.
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr std::size_t bytesPerPixel(PixelFormat p_format)
{
    switch (p_format)
    {
        case PixelFormat::Gray8:
            return 1U;
        case PixelFormat::RGB8:
            return 3U;
        case PixelFormat::RGBA8:
        case PixelFormat::Depth32F:
            return 4U;
    }
    return 1U;
}

// ****************************************************************************
/// Owning image with rows stored top to bottom and no padding.
///
/// Why its own type: the detectors and the cameras share images without
/// depending on OpenGL, OpenCV or a driver. @ref resize keeps the memory
/// when the size does not grow, so a camera reuses the same buffer frame
/// after frame. Another library can wrap the buffer without a copy, as a
/// demo does:
/// @code
/// cv::Mat view(int(image.getHeight()), int(image.getWidth()), CV_8UC3,
///              image.getData());
/// @endcode
///
/// Reading a pixel:
/// @code
/// robotik::Image image(640, 480, robotik::PixelFormat::RGB8);
/// std::uint8_t const* p = image.getRow(y) + 3 * x;
/// std::uint8_t red = p[0], green = p[1], blue = p[2];
/// @endcode
// ****************************************************************************
class Image
{
public:

    // -------------------------------------------------------------------------
    /// Builds an empty image ("no data").
    // -------------------------------------------------------------------------
    Image() = default;

    // -------------------------------------------------------------------------
    /// @param p_width Width in pixels.
    /// @param p_height Height in pixels.
    /// @param p_format Pixel layout.
    // -------------------------------------------------------------------------
    Image(std::uint32_t p_width, std::uint32_t p_height, PixelFormat p_format)
    {
        resize(p_width, p_height, p_format);
    }

    // -------------------------------------------------------------------------
    /// Changes the size and the pixel layout. The old pixels are not kept:
    /// write every pixel after it.
    /// @param p_width Width in pixels.
    /// @param p_height Height in pixels.
    /// @param p_format Pixel layout.
    // -------------------------------------------------------------------------
    void
    resize(std::uint32_t p_width, std::uint32_t p_height, PixelFormat p_format)
    {
        m_width = p_width;
        m_height = p_height;
        m_format = p_format;
        m_pixels.resize(std::size_t(p_width) * p_height *
                        bytesPerPixel(p_format));
    }

    // -------------------------------------------------------------------------
    /// Releases the pixels: an empty image means "no data" (a camera
    /// without a source).
    // -------------------------------------------------------------------------
    void clear()
    {
        m_width = 0;
        m_height = 0;
        m_pixels.clear();
    }

    // -------------------------------------------------------------------------
    /// Gives the pixels of one row, read as @p T (for example
    /// @c getRow<float>(y) for a depth image).
    /// @tparam T Type of one channel.
    /// @param p_y Row index, 0 at the top.
    /// @return The first channel of the first pixel of the row.
    /// @note The row is aligned for @c T: @c operator new aligns the buffer
    /// on at least 16 bytes, and a row of a format made of @c T holds a whole
    /// number of @c T. Checked by an assert in debug builds.
    // -------------------------------------------------------------------------
    template <typename T = std::uint8_t>
    [[nodiscard]] T* getRow(std::uint32_t p_y)
    {
        void* const first = m_pixels.data() + p_y * getStride();
        assert(reinterpret_cast<std::uintptr_t>(first) % alignof(T) == 0);
        return static_cast<T*>(first);
    }

    // -------------------------------------------------------------------------
    /// @copydoc getRow(std::uint32_t)
    // -------------------------------------------------------------------------
    template <typename T = std::uint8_t>
    [[nodiscard]] T const* getRow(std::uint32_t p_y) const
    {
        void const* const first = m_pixels.data() + p_y * getStride();
        assert(reinterpret_cast<std::uintptr_t>(first) % alignof(T) == 0);
        return static_cast<T const*>(first);
    }

    // -------------------------------------------------------------------------
    /// @return The first byte of the top-left pixel, to give the buffer to
    ///   another library without a copy.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint8_t* getData()
    {
        return m_pixels.data();
    }

    // -------------------------------------------------------------------------
    /// @copydoc getData()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint8_t const* getData() const
    {
        return m_pixels.data();
    }

    // -------------------------------------------------------------------------
    /// @return Every byte of the image, row after row, to fill or copy it
    ///   at once.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<std::uint8_t> getBytes()
    {
        return m_pixels;
    }

    // -------------------------------------------------------------------------
    /// @copydoc getBytes()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<std::uint8_t const> getBytes() const
    {
        return m_pixels;
    }

    // -------------------------------------------------------------------------
    /// @return True when the image holds no pixel: no data (a camera
    ///   without a source, an RGB camera asked for depth).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isEmpty() const
    {
        return m_pixels.empty();
    }

    // -------------------------------------------------------------------------
    /// @return The number of pixels in a row.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint32_t getWidth() const
    {
        return m_width;
    }

    // -------------------------------------------------------------------------
    /// @return The number of rows.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint32_t getHeight() const
    {
        return m_height;
    }

    // -------------------------------------------------------------------------
    /// @return The pixel layout: how to read the bytes of a pixel.
    // -------------------------------------------------------------------------
    [[nodiscard]] PixelFormat getFormat() const
    {
        return m_format;
    }

    // -------------------------------------------------------------------------
    /// @return The number of bytes of one row (no padding).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t getStride() const
    {
        return std::size_t(m_width) * bytesPerPixel(m_format);
    }

private:

    /// Pixels, row after row.
    std::vector<std::uint8_t> m_pixels;
    /// Width in pixels.
    std::uint32_t m_width = 0;
    /// Height in pixels.
    std::uint32_t m_height = 0;
    /// Pixel layout.
    PixelFormat m_format = PixelFormat::RGB8;
};

} // namespace robotik
