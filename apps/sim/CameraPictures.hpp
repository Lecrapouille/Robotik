// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Robot/Sensors/Camera.hpp"

#include "Compages/GPU/Texture.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

// ****************************************************************************
//! A picture written from the CPU (the last frame of a robot camera), shown
//! in an ImGui panel.
// ****************************************************************************
struct ShownPicture
{
    compages::gpu::Texture color;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    //! The frame and the kind of picture uploaded: a frame already shown is
    //! not sent again to the GPU at each frame of the interface.
    std::uint64_t sequence = ~std::uint64_t{ 0 };
    bool depth = false;

    bool resize(std::uint32_t p_width, std::uint32_t p_height);
};

// ****************************************************************************
//! The pictures of the robot cameras shown by the Cameras and Scene panels:
//! one texture per camera, uploaded only when the frame changes.
// ****************************************************************************
class CameraPictures
{
public:

    // Provide the latest image from robot camera @p_index for the ImGui panel.
    // With @p_depth, show depth if the camera provides it: near is bright, far
    // is dark, and missing depth is black. Upload only when the image or
    // display mode changes.
    bool show(std::size_t p_index, robotik::CameraFrame const& p_frame, bool p_depth);

    // Picture of robot camera @p_index uploaded by show.
    [[nodiscard]] ShownPicture const& get(std::size_t p_index);

private:

    std::vector<std::unique_ptr<ShownPicture>> m_frames;
    // Pixels of the last upload, kept to upload without an allocation.
    std::vector<std::byte> m_pixels;
};
