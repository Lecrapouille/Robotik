// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file OnnxVision.hpp
//! What the camera networks of the demos share: one ONNX session, the
//! resize of a picture into the square input of a network (letterbox), and
//! the removal of duplicate boxes (non-maximum suppression). Used by
//! YoloxDetector.hpp (objects and people) and by the face networks of
//! Reception. Header only, like PolicyRuntime.hpp: each plugin compiles it
//! with its own ONNX Runtime.
//!
//! @par Contract
//! - Promises: @ref vision::letterbox reuses the buffers it is given (no
//!   allocation after the first picture of a size).
//! - Expects: an RGB or RGBA picture (@ref vision::channels gives 0 for the
//!   others: the caller skips them).
//! - Errors: @ref vision::openModel throws @c std::runtime_error naming the
//!   file: it runs in the setup of a scenario, never in a step.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Sensors/Image.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace vision
{

// ****************************************************************************
//! One ONNX session with its names.
// ****************************************************************************
struct OnnxModel
{
    // -----------------------------------------------------------------------------
    explicit OnnxModel(std::filesystem::path const& p_file)
        : env(ORT_LOGGING_LEVEL_ERROR, "robotik_vision"),
          session(env, p_file.c_str(), options()),
          memory(
              Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
    {
        Ort::AllocatorWithDefaultOptions allocator;
        input = session.GetInputNameAllocated(0, allocator).get();
        for (std::size_t i = 0; i < session.GetOutputCount(); ++i)
        {
            outputs.push_back(
                session.GetOutputNameAllocated(i, allocator).get());
        }
    }

    // -----------------------------------------------------------------------------
    static Ort::SessionOptions options()
    {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(2);
        options.SetInterOpNumThreads(1);
        return options;
    }

    // -----------------------------------------------------------------------------
    //! Runs the network on a 1 x 3 x side x side tensor.
    std::vector<Ort::Value> run(std::vector<float>& p_input, int p_side)
    {
        std::array<int64_t, 4> const shape{ 1, 3, p_side, p_side };
        Ort::Value tensor = Ort::Value::CreateTensor<float>(
            memory, p_input.data(), p_input.size(), shape.data(), shape.size());
        char const* const in[] = { input.c_str() };
        std::vector<char const*> out;
        for (std::string const& name : outputs)
        {
            out.push_back(name.c_str());
        }
        return session.Run(Ort::RunOptions{ nullptr },
                           in,
                           &tensor,
                           1U,
                           out.data(),
                           out.size());
    }

    // -----------------------------------------------------------------------------
    //! The index of the output named @p p_name.
    std::size_t output(std::string const& p_name) const
    {
        auto const found = std::ranges::find(outputs, p_name);
        if (found == outputs.end())
        {
            throw std::runtime_error("ONNX model has no output '" + p_name +
                                     "'");
        }
        return static_cast<std::size_t>(found - outputs.begin());
    }

    Ort::Env env;
    Ort::Session session;
    Ort::MemoryInfo memory;
    std::string input;
    std::vector<std::string> outputs;
};

// -----------------------------------------------------------------------------
//! Opens a model; an error names the file.
inline std::unique_ptr<OnnxModel> openModel(std::filesystem::path const& p_file)
{
    try
    {
        return std::make_unique<OnnxModel>(p_file);
    }
    catch (Ort::Exception const& e)
    {
        throw std::runtime_error("ONNX model '" + p_file.string() +
                                 "': " + e.what());
    }
}

// -----------------------------------------------------------------------------
//! Bytes per pixel of a colour image, or 0 when it is not RGB or RGBA.
inline int channels(robotik::Image const& p_image)
{
    switch (p_image.getFormat())
    {
        case robotik::PixelFormat::RGB8:
            return 3;
        case robotik::PixelFormat::RGBA8:
            return 4;
        case robotik::PixelFormat::Gray8:
        case robotik::PixelFormat::Depth32F:
            return 0;
    }
    return 0;
}

// -----------------------------------------------------------------------------
//! Bilinear value of channel @p p_c (0 = R) at (x, y), or @p p_pad outside.
inline float sample(robotik::Image const& p_image,
                    int p_step,
                    float p_x,
                    float p_y,
                    int p_c,
                    float p_pad)
{
    int const w = static_cast<int>(p_image.getWidth());
    int const h = static_cast<int>(p_image.getHeight());
    if (p_x < 0.0F || p_y < 0.0F || p_x > float(w - 1) || p_y > float(h - 1))
    {
        return p_pad;
    }
    int const x0 = static_cast<int>(p_x);
    int const y0 = static_cast<int>(p_y);
    int const x1 = std::min(x0 + 1, w - 1);
    int const y1 = std::min(y0 + 1, h - 1);
    float const fx = p_x - float(x0);
    float const fy = p_y - float(y0);
    auto at = [&](int p_px, int p_py)
    {
        std::uint8_t const* row =
            p_image.getRow<std::uint8_t>(std::uint32_t(p_py));
        return float(row[p_px * p_step + p_c]);
    };
    float const top = at(x0, y0) * (1.0F - fx) + at(x1, y0) * fx;
    float const bottom = at(x0, y1) * (1.0F - fx) + at(x1, y1) * fx;
    return top * (1.0F - fy) + bottom * fy;
}

//! A part of an image, in pixels: the networks see only this part.
struct Region
{
    float x = 0.0F; //!< Left.
    float y = 0.0F; //!< Top.
    float w = 0.0F; //!< Width.
    float h = 0.0F; //!< Height.
};

//! One axis of a bilinear resize: for each output pixel, the two source
//! pixels and the weight of the second one; -1 outside the region.
struct Axis
{
    std::vector<int> first;
    std::vector<int> second;
    std::vector<float> weight;
};

// -----------------------------------------------------------------------------
//! The table of one axis: output pixel i reads the source at
//! start + (i + 0.5) / scale - 0.5, inside [start, start + length).
inline void fillAxis(Axis& p_axis,
                     int p_side,
                     float p_start,
                     float p_length,
                     float p_scale,
                     int p_size)
{
    std::size_t const n = std::size_t(p_side);
    p_axis.first.assign(n, -1);
    p_axis.second.assign(n, -1);
    p_axis.weight.assign(n, 0.0F);
    float const last = std::min(p_start + p_length, float(p_size)) - 1.0F;
    for (std::size_t i = 0; i < n; ++i)
    {
        float const u = p_start + (float(i) + 0.5F) / p_scale - 0.5F;
        if (u < p_start - 0.5F || u > last + 0.5F)
        {
            continue;
        }
        float const clamped =
            std::clamp(u, std::max(p_start, 0.0F), std::max(last, 0.0F));
        int const a = int(clamped);
        p_axis.first[i] = a;
        p_axis.second[i] = std::min(a + 1, p_size - 1);
        p_axis.weight[i] = clamped - float(a);
    }
}

// -----------------------------------------------------------------------------
//! Fills a 3 x side x side tensor with the region of the image scaled by
//! @p p_scale into the top left corner (letterbox); the rest is @p p_pad.
//! Channels in BGR order, or RGB when @p p_rgb. The two tables are made
//! once per call, so each output pixel costs four reads per channel.
inline void letterbox(robotik::Image const& p_image,
                      Region const& p_region,
                      int p_side,
                      float p_scale,
                      float p_pad,
                      bool p_rgb,
                      std::vector<float>& p_out,
                      Axis& p_columns,
                      Axis& p_rows)
{
    int const step = channels(p_image);
    std::size_t const plane = std::size_t(p_side) * std::size_t(p_side);
    p_out.assign(3U * plane, p_pad);
    fillAxis(p_columns,
             p_side,
             p_region.x,
             p_region.w,
             p_scale,
             int(p_image.getWidth()));
    fillAxis(p_rows,
             p_side,
             p_region.y,
             p_region.h,
             p_scale,
             int(p_image.getHeight()));
    // Output planes in network order: plane k reads source channel order[k].
    std::array<std::size_t, 3> const order =
        p_rgb ? std::array<std::size_t, 3>{ 0U, 1U, 2U }
              : std::array<std::size_t, 3>{ 2U, 1U, 0U };
    for (std::size_t y = 0; y < std::size_t(p_side); ++y)
    {
        if (p_rows.first[y] < 0)
        {
            continue;
        }
        std::uint8_t const* top =
            p_image.getRow<std::uint8_t>(std::uint32_t(p_rows.first[y]));
        std::uint8_t const* bottom =
            p_image.getRow<std::uint8_t>(std::uint32_t(p_rows.second[y]));
        float const fy = p_rows.weight[y];
        float* const out = p_out.data() + y * std::size_t(p_side);
        for (std::size_t x = 0; x < std::size_t(p_side); ++x)
        {
            if (p_columns.first[x] < 0)
            {
                continue;
            }
            std::size_t const a = std::size_t(p_columns.first[x] * step);
            std::size_t const b = std::size_t(p_columns.second[x] * step);
            float const fx = p_columns.weight[x];
            for (std::size_t k = 0; k < 3U; ++k)
            {
                std::size_t const c = order[k];
                float const up = float(top[a + c]) +
                                 (float(top[b + c]) - float(top[a + c])) * fx;
                float const down =
                    float(bottom[a + c]) +
                    (float(bottom[b + c]) - float(bottom[a + c])) * fx;
                out[k * plane + x] = up + (down - up) * fy;
            }
        }
    }
}

//! The tables of the two axes.
struct ResizeTables
{
    Axis columns;
    Axis rows;
};

// -----------------------------------------------------------------------------
//! The whole image as a region.
inline Region whole(robotik::Image const& p_image)
{
    return {
        0.0F, 0.0F, float(p_image.getWidth()), float(p_image.getHeight())
    };
}

// -----------------------------------------------------------------------------
//! Intersection over union of two boxes x0, y0, x1, y1.
inline float overlap(std::array<float, 4> const& p_a,
                     std::array<float, 4> const& p_b)
{
    float const w =
        std::max(0.0F, std::min(p_a[2], p_b[2]) - std::max(p_a[0], p_b[0]));
    float const h =
        std::max(0.0F, std::min(p_a[3], p_b[3]) - std::max(p_a[1], p_b[1]));
    float const inter = w * h;
    float const area_a = (p_a[2] - p_a[0]) * (p_a[3] - p_a[1]);
    float const area_b = (p_b[2] - p_b[0]) * (p_b[3] - p_b[1]);
    return inter / std::max(1e-6F, area_a + area_b - inter);
}

// -----------------------------------------------------------------------------
//! Indexes of the boxes kept by non-maximum suppression, best first.
inline std::vector<std::size_t>
suppress(std::vector<std::array<float, 4>> const& p_boxes,
         std::vector<float> const& p_scores,
         float p_overlap)
{
    std::vector<std::size_t> order(p_boxes.size());
    std::iota(order.begin(), order.end(), 0U);
    std::ranges::sort(order,
                      [&](std::size_t a, std::size_t b) noexcept
                      { return p_scores[a] > p_scores[b]; });
    std::vector<std::size_t> kept;
    for (std::size_t const i : order)
    {
        bool const duplicate = std::ranges::any_of(
            kept,
            [&](std::size_t k) noexcept
            { return overlap(p_boxes[i], p_boxes[k]) > p_overlap; });
        if (!duplicate)
        {
            kept.push_back(i);
        }
    }
    return kept;
}

} // namespace vision
