// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// In place of OffscreenGpu.cpp on a system without EGL (robotik.mk).

#include "RobotIK/Viewer/OffscreenGpu.hpp"

namespace robotik
{

struct OffscreenGpu::Impl
{
};

// -----------------------------------------------------------------------------
OffscreenGpu::OffscreenGpu() = default;
OffscreenGpu::OffscreenGpu(OffscreenGpu&&) noexcept = default;
OffscreenGpu& OffscreenGpu::operator=(OffscreenGpu&&) noexcept = default;
OffscreenGpu::~OffscreenGpu() = default;

// -----------------------------------------------------------------------------
Result<OffscreenGpu> OffscreenGpu::open()
{
    return failure("An OpenGL context without a window needs Linux (EGL)");
}

} // namespace robotik
