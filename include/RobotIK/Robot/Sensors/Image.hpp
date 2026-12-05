// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Image.hpp
//! Stores an image as a list of pixels, starting at its top-left corner.
//!
//! It is the only image type of RobotIK, so detectors do not depend on OpenGL,
//! OpenCV or a camera driver.
//!
//! @par Contract
//! - Promises: one packed buffer, rows from top to bottom, no padding.
// ****************************************************************************

#pragma once

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Pixel layouts handled by RobotIK.
// ****************************************************************************
enum class PixelFormat : std::uint8_t
{
    Gray8,    //!< One byte per pixel.
    RGB8,     //!< Three bytes per pixel, R first.
    RGBA8,    //!< Four bytes per pixel.
    Depth32F, //!< One float per pixel: distance along the optical axis (m).
};

// ----------------------------------------------------------------------------
//! Size of one pixel.
//! @param p_format Pixel layout.
//! @return The number of bytes of one pixel.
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
//! One pixel of a @ref PixelFormat::RGB8 image, to read a row as pixels
//! rather than bytes: `image.getRow<Rgb8>(y)[x].red`.
// ****************************************************************************
struct Rgb8
{
    std::uint8_t red;   //!< 0 to 255.
    std::uint8_t green; //!< 0 to 255.
    std::uint8_t blue;  //!< 0 to 255.
};
static_assert(sizeof(Rgb8) == 3U, "an RGB8 pixel is three bytes");

// ****************************************************************************
//! One pixel of a @ref PixelFormat::RGBA8 image.
// ****************************************************************************
struct Rgba8
{
    std::uint8_t red;   //!< 0 to 255.
    std::uint8_t green; //!< 0 to 255.
    std::uint8_t blue;  //!< 0 to 255.
    std::uint8_t alpha; //!< 0 (transparent) to 255 (opaque).
};
static_assert(sizeof(Rgba8) == 4U, "an RGBA8 pixel is four bytes");

// ****************************************************************************
//! Owning image with rows stored top to bottom and no padding.
//!
//! Why its own type: the detectors and the cameras share images without
//! depending on OpenGL, OpenCV or a driver. @ref resize keeps the memory
//! when the size does not grow, so a camera reuses the same buffer frame
//! after frame. Another library can wrap the buffer without a copy, as a
//! demo does:
//! @code
//! cv::Mat view(int(image.getHeight()), int(image.getWidth()), CV_8UC3,
//!              image.getData());
//! @endcode
//!
//! Reading the pixels, as @c cv::Mat::forEach does:
//! @code
//! // demos/PickAndPlace/src/ColorDetector.cpp
//! image.forEachPixel<robotik::Rgb8>(
//!     [&](std::uint32_t p_x, std::uint32_t p_y, robotik::Rgb8 const& p_rgb)
//!     { mask[p_y * width + p_x] = isRed(p_rgb); });
//! @endcode
//! One pixel: @c image.getRow<robotik::Rgb8>(y)[x]; a depth:
//! @c image.getRow<float>(y)[x].
// ****************************************************************************
class Image
{
public:

    // -------------------------------------------------------------------------
    //! Builds an empty image ("no data").
    // -------------------------------------------------------------------------
    Image() = default;

    // -------------------------------------------------------------------------
    //! @param p_width Width in pixels.
    //! @param p_height Height in pixels.
    //! @param p_format Pixel layout.
    // -------------------------------------------------------------------------
    Image(std::uint32_t p_width, std::uint32_t p_height, PixelFormat p_format)
    {
        resize(p_width, p_height, p_format);
    }

    // -------------------------------------------------------------------------
    //! Changes the size and the pixel layout. The old pixels are not kept:
    //! write every pixel after it.
    //! @param p_width Width in pixels.
    //! @param p_height Height in pixels.
    //! @param p_format Pixel layout.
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
    //! Releases the pixels: an empty image means "no data" (a camera
    //! without a source).
    // -------------------------------------------------------------------------
    void clear()
    {
        m_width = 0;
        m_height = 0;
        m_pixels.clear();
    }

    // -------------------------------------------------------------------------
    //! Read one image row as values of type @p T. For a depth image, use @c
    //! getRow<float>(y).
    //! @tparam T Type of one channel.
    //! @param p_y Row index, 0 at the top.
    //! @return The first channel of the first pixel of the row.
    //! @note The row is aligned for @c T: @c operator new aligns the buffer
    //! on at least 16 bytes, and a row of a format made of @c T holds a whole
    //! number of @c T. Checked by an assert in debug builds.
    // -------------------------------------------------------------------------
    template <typename T = std::uint8_t>
    [[nodiscard]] T* getRow(std::uint32_t p_y)
    {
        void* const first = m_pixels.data() + p_y * getStride();
        assert(reinterpret_cast<std::uintptr_t>(first) % alignof(T) == 0);
        return static_cast<T*>(first);
    }

    // -------------------------------------------------------------------------
    //! @copydoc getRow(std::uint32_t)
    // -------------------------------------------------------------------------
    template <typename T = std::uint8_t>
    [[nodiscard]] T const* getRow(std::uint32_t p_y) const
    {
        void const* const first = m_pixels.data() + p_y * getStride();
        assert(reinterpret_cast<std::uintptr_t>(first) % alignof(T) == 0);
        return static_cast<T const*>(first);
    }

    // -------------------------------------------------------------------------
    //! Calls @p p_visit on each pixel, row after row from the top: the loop
    //! on @c y then @c x that every detector writes, done once.
    //! @tparam Pixel Type of one pixel, of the size of the format: @ref Rgb8,
    //!   @ref Rgba8, @c std::uint8_t (Gray8), @c float (Depth32F). Checked
    //!   by an assert in debug builds.
    //! @param p_visit Called as @c p_visit(x, y, pixel); @c pixel is a
    //!   reference that may be written in a non-const image.
    // -------------------------------------------------------------------------
    template <typename Pixel, typename Visit>
    void forEachPixel(Visit&& p_visit)
    {
        assert(sizeof(Pixel) == bytesPerPixel(m_format));
        for (std::uint32_t y = 0; y < m_height; ++y)
        {
            Pixel* const row = getRow<Pixel>(y);
            for (std::uint32_t x = 0; x < m_width; ++x)
            {
                p_visit(x, y, row[x]);
            }
        }
    }

    // -------------------------------------------------------------------------
    //! @copydoc forEachPixel(Visit&&)
    // -------------------------------------------------------------------------
    template <typename Pixel, typename Visit>
    void forEachPixel(Visit&& p_visit) const
    {
        assert(sizeof(Pixel) == bytesPerPixel(m_format));
        for (std::uint32_t y = 0; y < m_height; ++y)
        {
            Pixel const* const row = getRow<Pixel>(y);
            for (std::uint32_t x = 0; x < m_width; ++x)
            {
                p_visit(x, y, row[x]);
            }
        }
    }

    // -------------------------------------------------------------------------
    //! @return The first byte of the top-left pixel, to give the buffer to
    //!   another library without a copy.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint8_t* getData()
    {
        return m_pixels.data();
    }

    // -------------------------------------------------------------------------
    //! @copydoc getData()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint8_t const* getData() const
    {
        return m_pixels.data();
    }

    // -------------------------------------------------------------------------
    //! @return Every byte of the image, row after row, to fill or copy it
    //!   at once.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<std::uint8_t> getBytes()
    {
        return m_pixels;
    }

    // -------------------------------------------------------------------------
    //! @copydoc getBytes()
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<std::uint8_t const> getBytes() const
    {
        return m_pixels;
    }

    // -------------------------------------------------------------------------
    //! @return True when the image holds no pixel: no data (a camera
    //!   without a source, an RGB camera asked for depth).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isEmpty() const
    {
        return m_pixels.empty();
    }

    // -------------------------------------------------------------------------
    //! @return The number of pixels in a row.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint32_t getWidth() const
    {
        return m_width;
    }

    // -------------------------------------------------------------------------
    //! @return The number of rows.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint32_t getHeight() const
    {
        return m_height;
    }

    // -------------------------------------------------------------------------
    //! @return The pixel layout: how to read the bytes of a pixel.
    // -------------------------------------------------------------------------
    [[nodiscard]] PixelFormat getFormat() const
    {
        return m_format;
    }

    // -------------------------------------------------------------------------
    //! @return The number of bytes of one row (no padding).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t getStride() const
    {
        return std::size_t(m_width) * bytesPerPixel(m_format);
    }

private:

    //! Pixels, row after row.
    std::vector<std::uint8_t> m_pixels;
    //! Width in pixels.
    std::uint32_t m_width = 0;
    //! Height in pixels.
    std::uint32_t m_height = 0;
    //! Pixel layout.
    PixelFormat m_format = PixelFormat::RGB8;
};

} // namespace robotik
