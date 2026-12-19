// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


#include "RobotIK/Viewer/OffscreenGpu.hpp"

#include "Compages/GPU/Errors.hpp"
#include "Compages/GPU/GPU.hpp"
#if !defined(__EMSCRIPTEN__)
#    include "Compages/Headless/HeadlessContext.hpp"
#endif

#include <optional>

namespace robotik
{

// ****************************************************************************
//! The context and the state of the GPU layer on it.
// ****************************************************************************
struct OffscreenGpu::Impl
{
    // -------------------------------------------------------------------------
    ~Impl()
    {
        // The GPU objects are freed through the context: it goes after.
        if (started)
        {
            compages::gpu::shutdown();
        }
    }

#if !defined(__EMSCRIPTEN__)
    std::optional<compages::HeadlessContext> context;
#endif
    bool started = false;
};

// -----------------------------------------------------------------------------
OffscreenGpu::OffscreenGpu() : m_impl(std::make_unique<Impl>()) {}

OffscreenGpu::OffscreenGpu(OffscreenGpu&&) noexcept = default;
OffscreenGpu& OffscreenGpu::operator=(OffscreenGpu&&) noexcept = default;
OffscreenGpu::~OffscreenGpu() = default;

// -----------------------------------------------------------------------------
Result<OffscreenGpu> OffscreenGpu::open()
{
#if defined(__EMSCRIPTEN__)
    return failure("No OpenGL context without a window in a web page");
#else
    OffscreenGpu gpu;
    auto opened = compages::HeadlessContext::open();
    if (!opened)
    {
        return failure(opened.error());
    }
    gpu.m_impl->context.emplace(std::move(opened.value()));
    if (auto started = compages::gpu::init(&compages::HeadlessContext::load); !started)
    {
        return failure(started.error());
    }
    gpu.m_impl->started = true;
    // A scene built before without a GPU may have left an error in the
    // frame error channel of Compages, which is global: it is not ours.
    if (compages::gpu::hasFrameError())
    {
        (void)compages::gpu::takeFrameError();
    }
    return gpu;
#endif
}

} // namespace robotik
