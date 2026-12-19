// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RenderedCamera.hpp
//! Gives a simulated robot camera its pictures: Compages draws the 3D scene
//! from the place of the camera, and the camera reads the pixels.
//!
//! Without it, a camera of a simulation has no picture (headless run, see
//! @c perception.blind in doc/reference/scenario-file.md). A
//! @ref robotik::RenderedScene makes one for each camera of the world.
//!
//! @par Contract
//! - Promises: the camera does not see the helps drawn for the operator
//!   (entities marked @c RenderFlags::Helper), so they cannot fool the
//!   perception.
//! - Expects: an OpenGL context current on the thread that calls
//!   @ref robotik::RenderedCamera::capture. The robot needs its picture
//!   during the step, so a simulation whose cameras are drawn steps on the
//!   thread of that context (the other hooks of the view wait for
//!   @ref robotik::RenderedScene::render).
//! - Errors: @ref robotik::RenderedCamera::capture returns false and keeps
//!   the last picture when the GPU fails.
//! - Not real time: it draws a whole scene and allocates the picture at the
//!   first capture and when its size changes
//!   (doc/architecture/14-the-real-time-core.md).
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Sensors/Camera.hpp"

#include "Compages/Renderer/Render/RenderTarget.hpp"
#include "Compages/World/Entity.hpp"

namespace robotik
{

class RenderedScene;

// ****************************************************************************
//! A robot camera drawn by Compages: the source of the pictures of a
//! @ref robotik::Camera.
//!
//! Why a frame source: the robot code reads a picture through
//! @ref robotik::FrameSource, the same way on a real USB camera and here.
//! When: made by @ref robotik::RenderedScene::makeFrameSource while the
//! simulation loads its world; a host reads @ref getTarget to show what the
//! camera drew last.
//!
//! @code
//! // In a panel of the simulator: the last picture drawn by the camera.
//! if (auto const* source =
//!         dynamic_cast<robotik::RenderedCamera const*>(camera.getSource());
//!     source != nullptr && source->getTarget().valid())
//! {
//!     compages::renderer::RenderTarget const& drawn = source->getTarget();
//!     show(drawn.color(), drawn.width(), drawn.height());
//! }
//! @endcode
// ****************************************************************************
class RenderedCamera final: public FrameSource
{
public:

    // -------------------------------------------------------------------------
    //! Adds a camera entity to the scene of @p_owner, fixed to @p_link at
    //! the mount of @p_camera, with its field of view. The active camera of
    //! the scene does not change. The first capture sends what waits to the
    //! GPU (@ref RenderedScene::upload).
    // -------------------------------------------------------------------------
    RenderedCamera(RenderedScene& p_owner,
                   Camera const& p_camera,
                   compages::world::Entity p_link);

    // -------------------------------------------------------------------------
    //! Draws the scene from the camera and writes the colours (RGB8, top
    //! row first) and, for an RGB-D camera, the depth along the optical axis
    //! (+infinity where nothing was drawn) into @p_frame.
    //! @return false when the GPU could not draw or read the picture.
    // -------------------------------------------------------------------------
    bool capture(Camera const& p_camera, CameraFrame& p_frame) noexcept override;

    // -------------------------------------------------------------------------
    //! Moves the camera entity to the mount of @p_camera: call it after a
    //! change of the mount (a calibration), before the next capture.
    // -------------------------------------------------------------------------
    void sync(Camera const& p_camera);

    //! The picture drawn by the last capture; invalid before the first one.
    [[nodiscard]] compages::renderer::RenderTarget const& getTarget() const
    {
        return m_target;
    }

private:

    //! The view that owns the scene: sends it to the GPU before a capture.
    RenderedScene& m_owner;
    compages::world::Entity m_entity;
    compages::renderer::RenderTarget m_target;
};

} // namespace robotik
