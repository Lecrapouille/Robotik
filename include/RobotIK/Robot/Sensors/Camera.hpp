// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Camera.hpp
//! Describes a robot camera, its images and the source that provides them.
//!
//! RobotIK owns the idea of a camera; it does not render nor grab images. A
//! @ref robotik::FrameSource does: the simulator renders with Compages, a
//! demo grabs a USB camera, a test makes pixels. The code that reads the
//! images sees only @ref robotik::CameraFrame (images in memory), never
//! OpenGL, OpenCV or a driver.
//!
//! Optical frame convention (OpenCV, AprilTag, ROS): @c +Z looks forward,
//! @c +X goes right in the image and @c +Y goes down.
//!
//! @par Contract
//! - Promises: @c frames is emitted once per captured frame; nothing is
//!   emitted when no @ref robotik::FrameSource is connected (headless).
//! - Expects: the source fills the image in the size of the intrinsics.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Common/Signal.hpp"
#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Robot/Sensors/Sensor.hpp"

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Describes how camera coordinates map to pixels using the pinhole model.
//! It stores image dimensions, focal lengths and the point where the forward
//! axis meets the image. That point is called the principal point. These
//! settings use pixels.
//!
//! @code
//! auto const k = robotik::CameraIntrinsics::fromFov(640, 480, Radians(1.0));
//! // The middle pixel looks straight ahead: +Z.
//! robotik::Vector3 const ray = k.ray(320.0, 240.0);
//! if (auto const px = k.project(robotik::Vector3(0.1, 0.0, 1.0)))
//!     std::cout << (*px)[0] << ", " << (*px)[1] << '\n';
//! @endcode
// ****************************************************************************
struct CameraIntrinsics
{
    std::uint32_t width = 320;  //!< Image width (px).
    std::uint32_t height = 240; //!< Image height (px).
    double fx = 171.0;          //!< Horizontal focal length (px).
    double fy = 171.0;          //!< Vertical focal length (px).
    double cx = 160.0;          //!< Principal point, column (px).
    double cy = 120.0;          //!< Principal point, row (px).

    // -------------------------------------------------------------------------
    //! Builds the intrinsics of a simple camera: square pixels, optical axis
    //! in the middle of the image.
    //! @param p_width Image width (px).
    //! @param p_height Image height (px).
    //! @param p_fov Vertical field of view.
    //! @return The intrinsics.
    // -------------------------------------------------------------------------
    [[nodiscard]] static CameraIntrinsics
    fromFov(std::uint32_t p_width, std::uint32_t p_height, Radians p_fov);

    // -------------------------------------------------------------------------
    //! Finds the pixel where a point is seen.
    //! @param p_point Point in the optical frame (m).
    //! @return Its pixel (column, row), or nothing when it is behind the
    //!   camera.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::optional<std::array<double, 2>>
    project(Vector3 const& p_point) const;

    // -------------------------------------------------------------------------
    //! @param p_u Column (px).
    //! @param p_v Row (px).
    //! @return The direction seen through the pixel, a unit vector in the
    //!   optical frame: cast it to find what the pixel shows.
    // -------------------------------------------------------------------------
    [[nodiscard]] Vector3 ray(double p_u, double p_v) const;

    // -------------------------------------------------------------------------
    //! @return The vertical angle that the image covers (field of view).
    // -------------------------------------------------------------------------
    [[nodiscard]] Radians fov() const;
};

// ****************************************************************************
//! One capture: images plus where and when they were taken.
//!
//! @code
//! robotik::CameraFrame const& f = camera.frame();
//! if (f.valid && !f.depth.isEmpty())
//! {
//!     std::uint32_t const middle = f.intrinsics.height / 2;
//!     float const z = f.depth.row<float>(middle)[f.intrinsics.width / 2];
//! }
//! @endcode
// ****************************************************************************
struct CameraFrame: Measurement
{
    //! Color image (@ref PixelFormat::RGB8 or Gray8).
    Image rgb;
    //! Depth image (@ref PixelFormat::Depth32F), empty for an RGB camera.
    Image depth;
    //! Intrinsics the images were taken with.
    CameraIntrinsics intrinsics;
    //! Optical frame in the robot base frame at capture time.
    Pose pose;
    //! Estimated base of the robot in the world at capture time: with
    //! @ref pose, where the camera was when it saw. A picture may be read
    //! some steps later, when the robot already moved.
    Pose base;
};

class Camera;

// ****************************************************************************
//! Fills a @ref CameraFrame: a renderer, a camera driver, or a test that
//! makes pixels. The camera asks its source at each of its samples.
//!
//! @code
//! class GrayTest final : public robotik::FrameSource
//! {
//! public:
//!     bool capture(robotik::Camera const&,
//!                  robotik::CameraFrame& p_frame) override
//!     {
//!         auto const& k = p_frame.intrinsics;
//!         p_frame.rgb.resize(k.width, k.height, robotik::PixelFormat::RGB8);
//!         std::ranges::fill(p_frame.rgb.bytes(), std::uint8_t(128));
//!         return true;
//!     }
//! };
//! @endcode
// ****************************************************************************
class FrameSource
{
public:

    virtual ~FrameSource() = default;

    // -------------------------------------------------------------------------
    //! Writes the images of a frame.
    //! @param p_camera Camera asking for the images.
    //! @param p_frame Frame to fill; its pose, stamp and intrinsics are
    //!   already set to the sample. A source whose images show an earlier
    //!   instant (drawn after the steps) writes that stamp, the pose and the
    //!   base of then: a frame never mixes the images of one instant with the pose of
    //!   another.
    //! @return False when no image could be produced.
    // -------------------------------------------------------------------------
    virtual bool capture(Camera const& p_camera, CameraFrame& p_frame) noexcept = 0;
};

// ****************************************************************************
//! Where the camera is and how it samples.
//!
//! @code
//! robotik::CameraDesc config;
//! config.parent = "link6";
//! config.intrinsics =
//!     robotik::CameraIntrinsics::fromFov(320, 240, Radians(0.9));
//! config.frequency = 15.0;
//! config.depth = true;
//! @endcode
// ****************************************************************************
struct CameraDesc
{
    //! Link carrying the camera; empty for the robot base.
    std::string parent;
    //! Optical frame in the parent link frame.
    Pose mount;
    //! Image geometry.
    CameraIntrinsics intrinsics;
    //! Capture rate in Hz.
    Frequency frequency{ 30.0 };
    //! True for an RGB-D camera (the source should fill the depth image).
    bool depth = false;
    //! Gaussian noise on color channels, as a fraction of 255 (0: none).
    double noise = 0.0;
};

// ****************************************************************************
//! A camera of the robot.
//!
//! Frames are handed to the callbacks as soon as they are captured: a
//! camera has no latency model (it would have to queue images). Without a
//! source (headless run) it produces no frame.
//!
//! @code
//! auto& camera = runtime.addSensor<robotik::Camera>(
//!     "wrist_camera", robotik::CameraDesc{ .parent = "link6" });
//! camera.setSource(&renderer_camera);
//! camera.onFrame([&](robotik::CameraFrame const& p_frame) {
//!     pipeline.process(p_frame);
//! });
//! @endcode
// ****************************************************************************
class Camera final: public Sensor
{
public:

    //! Function called with each new frame.
    using Callback = std::function<void(CameraFrame const&)>;

    // -------------------------------------------------------------------------
    //! @param p_name Camera name, also its resource name.
    //! @param p_config Mount, intrinsics, rate, depth and noise.
    // -------------------------------------------------------------------------
    explicit Camera(std::string p_name, CameraDesc p_config = {});

    //! Emitted after every capture with the new frame, to the slots in
    //! connection order.
    Signal<CameraFrame const&> frames;

    // -------------------------------------------------------------------------
    //! Calls a function after every capture (a shortcut for @c frames.connect).
    //! @param p_callback Function receiving the frame.
    //! @return Handle to disconnect it from @ref frames.
    // -------------------------------------------------------------------------
    Signal<CameraFrame const&>::Id onFrame(Callback p_callback)
    {
        return frames.connect(std::move(p_callback));
    }

    // -------------------------------------------------------------------------
    //! Marks the current frame invalid: the resource of the camera failed.
    // -------------------------------------------------------------------------
    void invalidate() noexcept override
    {
        m_frame.valid = false;
    }

    // -------------------------------------------------------------------------
    //! @return The last captured frame, for code that reads it when it needs
    //!   it instead of waiting for @ref frames. Empty images before the
    //!   first capture.
    // -------------------------------------------------------------------------
    [[nodiscard]] CameraFrame const& frame() const
    {
        return m_frame;
    }

    // -------------------------------------------------------------------------
    //! Restarts the noise generator (a new run): the same seed gives the
    //! same noise.
    //! @param p_seed Seed of the noise.
    // -------------------------------------------------------------------------
    void setSeed(Seed p_seed) override
    {
        m_random = Random(p_seed);
    }

    // -------------------------------------------------------------------------
    //! Moves the camera on its link (a scenario logic, a calibration). The
    //! next sample sees from there.
    //! @param p_mount Optical frame in the parent link.
    // -------------------------------------------------------------------------
    void setMount(Pose const& p_mount)
    {
        m_config.mount = p_mount;
    }

    // -------------------------------------------------------------------------
    //! Connects what gives the images. Headless, there is none and the
    //! camera captures nothing.
    //! @param p_source Source, not owned; null disconnects.
    // -------------------------------------------------------------------------
    void setSource(FrameSource* p_source)
    {
        m_source = p_source;
    }

    // -------------------------------------------------------------------------
    //! @return What gives the images, or null (headless).
    // -------------------------------------------------------------------------
    [[nodiscard]] FrameSource* source() const
    {
        return m_source;
    }

    // -------------------------------------------------------------------------
    //! @return The mount, intrinsics, rate, depth and noise of the camera.
    // -------------------------------------------------------------------------
    [[nodiscard]] CameraDesc const& config() const
    {
        return m_config;
    }

    // -------------------------------------------------------------------------
    //! @return The image geometry, to turn a pixel into a direction.
    // -------------------------------------------------------------------------
    [[nodiscard]] CameraIntrinsics const& intrinsics() const
    {
        return m_config.intrinsics;
    }

    // -------------------------------------------------------------------------
    //! Finds the link of the sensor once (see @c Sensor::prepare).
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(RobotRuntime const& p_robot) override;

protected:

    //! Asks the source for images, adds the noise, calls the callbacks.
    bool sample(RobotRuntime const& p_robot, Seconds p_now) noexcept override;

private:

    //! Camera placement, image settings, capture rate, depth option and
    //! measurement error.
    CameraDesc m_config;
    //! Image source, not owned.
    FrameSource* m_source = nullptr;
    //! Last captured frame.
    CameraFrame m_frame;
    //! Noise generator.
    Random m_random;
    //! Link the camera hangs from (the base when no parent), found by
    //! @ref prepare.
    LinkRef m_link;
    //! True once @ref m_link is found.
    bool m_resolved = false;
};

} // namespace robotik
