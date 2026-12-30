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
//! A @ref robotik::RenderedScene makes one for each camera of the world that
//! has no source of its own, when the scenario reads pictures
//! (@c perception.fidelity @c sensed): a window never decides it
//! (doc/concepts/12-simulated-and-real-sensors.md).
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
//! - Promises: a picture given to the camera carries the time and the
//!   optical pose of the world it shows (@c CameraFrame::stamp and
//!   @c CameraFrame::pose), even when it is drawn after the steps of a
//!   pool (@ref robotik::SceneFeed::setDeferred): then its stamp is the
//!   step before the sample that takes it.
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
//! When: made by the view when it attaches to the feed of a simulation
//! (@ref robotik::RenderedScene::attach), for each camera the feed lists
//! (@ref robotik::SimulatedCell::feedCameras); a host reads @ref target
//! to show what the camera drew last.
//!
//! How: the picture is drawn after the step, not during it. A sample of the
//! camera that finds no new picture asks for one and takes nothing; the
//! scene draws the cameras that asked once the step ended
//! (@ref RenderedScene::renderCameras), on the thread of the OpenGL
//! context; the next sample takes the picture. The robot so sees the world
//! of the end of the step before, as a real camera that has a latency, and
//! the copies of a pool can step on other threads.
//!
//! @code
//! // In a panel of the simulator: the last picture drawn by the camera.
//! if (auto const* source =
//!         dynamic_cast<robotik::RenderedCamera const*>(camera.source());
//!     source != nullptr && source->target().valid())
//! {
//!     compages::renderer::RenderTarget const& drawn = source->target();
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
    //! Removes the camera entity from the world: a view attached again
    //! makes a new one.
    ~RenderedCamera() override;

    // -------------------------------------------------------------------------
    //! Gives @p_frame the picture drawn after the last step: the colours
    //! (RGB8, top row first) and, for an RGB-D camera, the depth along the
    //! optical axis (+infinity where nothing was drawn). Each picture is
    //! given once. Without a new picture, asks for one (@ref render).
    //!
    //! The stamp and the pose of @p_frame become those of the world drawn:
    //! the time given to @ref render, and the pose the camera had then (from
    //! this capture, or from the one that asked). A picture of a time no
    //! capture saw is dropped and asked again: it is never given with
    //! another pose.
    //! @return false when there is no new picture yet.
    // -------------------------------------------------------------------------
    bool capture(Camera const& p_camera, CameraFrame& p_frame) noexcept override;

    // -------------------------------------------------------------------------
    //! Draws the scene from the camera when a capture asked for a picture
    //! since the last one: the next capture takes it. Call it on the thread
    //! where the OpenGL context is current, between two steps, when the
    //! scene shows the world of @p_now.
    //! @param p_now Time of the world drawn (the time of the last step).
    // -------------------------------------------------------------------------
    void render(Seconds p_now) noexcept;

    // -------------------------------------------------------------------------
    //! Drops the picture not taken and the request: a new run starts.
    // -------------------------------------------------------------------------
    void forget() noexcept;

    // -------------------------------------------------------------------------
    //! Moves the camera entity to the mount of @p_camera: call it after a
    //! change of the mount (a calibration), before the next capture.
    // -------------------------------------------------------------------------
    void sync(Camera const& p_camera);

    //! The picture drawn by the last capture; invalid before the first one.
    [[nodiscard]] compages::renderer::RenderTarget const& target() const
    {
        return m_target;
    }

private:

    //! Draws the picture into @ref m_picture.
    //! @return false when the GPU could not draw or read it.
    bool draw() noexcept;

    //! The view that owns the scene: sends it to the GPU before a capture.
    RenderedScene& m_owner;
    //! The sensor drawn; lives as long as the simulation that owns the scene.
    Camera const& m_camera;
    compages::world::Entity m_entity;
    compages::renderer::RenderTarget m_target;
    //! The last picture drawn, waiting for a capture.
    CameraFrame m_picture;
    //! Time and optical pose given by the last capture that found no new
    //! picture: in a pool, @ref render draws that world after the steps.
    Seconds m_asked_at{ -1.0 };
    Pose m_asked_pose{};
    //! Base of the robot at the same instant (@ref CameraFrame::base).
    Pose m_asked_base{};
    //! A capture asked for a picture: the next @ref render draws it.
    bool m_wanted = false;
    //! @ref m_picture holds a picture no capture took yet.
    bool m_fresh = false;
};

} // namespace robotik
