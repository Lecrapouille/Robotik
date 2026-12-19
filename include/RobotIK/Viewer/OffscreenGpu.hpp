// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// ****************************************************************************
//! @file OffscreenGpu.hpp
//! An OpenGL context without a window, for pictures of a simulation on a
//! computer without a screen: a test, a report, a reinforcement-learning
//! run that records videos (@c rgb_array).
//!
//! @par Contract
//! - Promises: while it lives, an OpenGL context is current on the thread
//!   that opened it, and the GPU layer of Compages is started on it; its
//!   destructor stops the GPU layer, then frees the context.
//! - Expects: one at a time, and no window open in the same program (the
//!   GPU layer of Compages is global). The simulations drawn with it are
//!   destroyed first.
//! - Errors: @ref robotik::OffscreenGpu::open returns why the computer
//!   cannot make the context (no GPU, no EGL, the web page).
//! - Not real time: it runs on the host, not on the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"

#include <memory>

namespace robotik
{

// ****************************************************************************
//! An OpenGL context without a window (EGL on Linux), with the GPU layer of
//! Compages started on it.
//!
//! Why: @ref RenderedScene::takePicture and the robot cameras need a
//! context, and a server has no screen to open a window on.
//! Why a class of RobotIK: the GPU layer of Compages lives in
//! librobotik-viewer, so it must be started from there.
//! Limits: Linux only; @ref open fails in the web page.
//!
//! @code
//! ROBOTIK_TRY_LET(gpu, robotik::OffscreenGpu::open());
//! robotik::RenderedScene* view = nullptr;
//! ROBOTIK_TRY_LET(run, robotik::StandaloneSimulation::open(
//!     file, nullptr, robotik::RenderedScene::maker({}, &view)));
//! ROBOTIK_TRY_LET(picture, view->takePicture(run.simulation().time(), 640, 480));
//! @endcode
// ****************************************************************************
class OffscreenGpu final
{
public:

    // -------------------------------------------------------------------------
    //! Makes the context, current on this thread, and starts the GPU layer
    //! on it.
    //! @return The context, or why it could not be made.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<OffscreenGpu> open();

    OffscreenGpu(OffscreenGpu&&) noexcept;
    OffscreenGpu& operator=(OffscreenGpu&&) noexcept;
    OffscreenGpu(OffscreenGpu const&) = delete;
    OffscreenGpu& operator=(OffscreenGpu const&) = delete;
    ~OffscreenGpu();

private:

    struct Impl;

    OffscreenGpu();

    //! The context and whether the GPU layer is started; null once moved.
    std::unique_ptr<Impl> m_impl;
};

} // namespace robotik
