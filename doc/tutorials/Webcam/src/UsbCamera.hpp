// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <opencv2/core.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace cv
{
class VideoCapture;
}

// ****************************************************************************
//! The images of a real camera, for a RobotIK camera: a USB webcam (V4L2
//! device), a camera number, or a video file.
//!
//! Why a thread: the driver gives an image when the camera has one (30 a
//! second for a webcam), and reading it blocks until then. The step loop of
//! the mission must not wait for the camera, so a thread reads the images
//! and keeps the last one; @ref capture copies it and never blocks.
//!
//! The image is resized to the intrinsics of the RobotIK camera (the world
//! file): the code that reads the frames sees the size it expects. The
//! intrinsics stay those of the world file: calibrate the webcam and write
//! its field of view there for exact angles.
//!
//! @code
//! auto camera = std::make_unique<UsbCamera>();
//! if (auto opened = camera->open("/dev/video0", 640, 480); !opened)
//!     std::cerr << opened.error() << '\n';
//! else
//!     webcam.setSource(camera.get());
//! @endcode
// ****************************************************************************
class UsbCamera final: public robotik::FrameSource
{
public:

    UsbCamera();
    //! Stops the thread and closes the device.
    ~UsbCamera() override;

    UsbCamera(UsbCamera const&) = delete;
    UsbCamera& operator=(UsbCamera const&) = delete;

    // -------------------------------------------------------------------------
    //! Opens the camera and starts reading its images.
    //! @param p_device "/dev/video0", a camera number ("0"), or a video file
    //!   (played in a loop, at its own rate).
    //! @param p_width Width asked to the camera (px); it may give another.
    //! @param p_height Height asked to the camera (px).
    //! @return A failure when the device does not open or gives no image.
    // -------------------------------------------------------------------------
    robotik::Result<void> open(std::string const& p_device,
                               std::uint32_t p_width,
                               std::uint32_t p_height);

    // -------------------------------------------------------------------------
    //! Copies the last image of the camera into the frame (RGB8, size of
    //! the intrinsics).
    //! @return False when the camera gave no new image since the last call.
    // -------------------------------------------------------------------------
    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) noexcept override;

    // -------------------------------------------------------------------------
    //! @return Number of images read from the camera since it opened.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::uint64_t countImages() const
    {
        return m_count.load();
    }

private:

    //! Reads the images until the destructor asks to stop.
    void read(std::stop_token p_stop);

    //! The device, used by the thread only once it runs.
    std::unique_ptr<cv::VideoCapture> m_capture;
    //! True for a video file: rewound at its end, read at its own rate.
    bool m_file = false;
    //! Images per second of a video file.
    double m_file_rate = 30.0;
    //! The last image read (BGR, as OpenCV gives it).
    cv::Mat m_last;
    //! Guards m_last.
    std::mutex m_mutex;
    //! Images read; the frame copies an image once.
    std::atomic<std::uint64_t> m_count{ 0 };
    //! Number of the image given by the last capture.
    std::uint64_t m_given = 0;
    //! The reader. Last member: stopped and joined first.
    std::jthread m_thread;
};
