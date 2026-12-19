// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "UsbCamera.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>

// -----------------------------------------------------------------------------
//! True when the text is a camera number ("0", "1").
static bool isNumber(std::string const& p_text)
{
    return !p_text.empty() &&
           std::ranges::all_of(
               p_text, [](char p_c) { return p_c >= '0' && p_c <= '9'; });
}

// -----------------------------------------------------------------------------
UsbCamera::UsbCamera() : m_capture(std::make_unique<cv::VideoCapture>()) {}

// -----------------------------------------------------------------------------
UsbCamera::~UsbCamera()
{
    // Stop the reader before the device it reads is closed.
    m_thread = {};
}

// -----------------------------------------------------------------------------
robotik::Result<void> UsbCamera::open(std::string const& p_device,
                                      std::uint32_t p_width,
                                      std::uint32_t p_height)
{
    m_thread = {};
    m_file = !isNumber(p_device) && !p_device.starts_with("/dev/");
    bool const opened = isNumber(p_device)
                            ? m_capture->open(std::stoi(p_device), cv::CAP_V4L2)
                        : m_file ? m_capture->open(p_device)
                                 : m_capture->open(p_device, cv::CAP_V4L2);
    if (!opened)
    {
        return robotik::failure("cannot open the camera '" + p_device +
                                "' (plugged in? another program using it?)");
    }
    if (m_file)
    {
        double const rate = m_capture->get(cv::CAP_PROP_FPS);
        m_file_rate = rate > 0.0 ? rate : 30.0;
    }
    else
    {
        (void)m_capture->set(cv::CAP_PROP_FRAME_WIDTH, double(p_width));
        (void)m_capture->set(cv::CAP_PROP_FRAME_HEIGHT, double(p_height));
    }
    // A camera that opens but gives no image (a metadata node of V4L2, as
    // /dev/video1 of most webcams) is refused now, not silently blind.
    cv::Mat first;
    if (!m_capture->read(first) || first.empty())
    {
        m_capture->release();
        return robotik::failure("the camera '" + p_device + "' gives no image");
    }
    {
        std::scoped_lock const lock(m_mutex);
        m_last = first;
    }
    m_count = 1;
    m_given = 0;
    m_thread = std::jthread([this](std::stop_token p_stop) { read(p_stop); });
    return robotik::success();
}

// -----------------------------------------------------------------------------
void UsbCamera::read(std::stop_token p_stop)
{
    cv::Mat image;
    while (!p_stop.stop_requested())
    {
        if (!m_capture->read(image) || image.empty())
        {
            if (m_file)
            {
                (void)m_capture->set(cv::CAP_PROP_POS_FRAMES,
                                     0.0); // play it again
            }
            else
            {
                // Unplugged: wait without burning a core; the robot sees no
                // new frame meanwhile.
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            continue;
        }
        {
            std::scoped_lock const lock(m_mutex);
            image.copyTo(m_last);
        }
        ++m_count;
        if (m_file)
        {
            // A file is read as fast as the disk goes: keep its own rate.
            std::this_thread::sleep_for(
                std::chrono::duration<double>(1.0 / m_file_rate));
        }
    }
}

// -----------------------------------------------------------------------------
bool UsbCamera::capture(robotik::Camera const& /*p_camera*/,
                        robotik::CameraFrame& p_frame) noexcept
{
    std::uint64_t const count = m_count.load();
    if (count == m_given)
    {
        return false;
    }
    cv::Mat bgr;
    {
        std::scoped_lock const lock(m_mutex);
        if (m_last.empty())
        {
            return false;
        }
        m_last.copyTo(bgr);
    }
    m_given = count;

    robotik::CameraIntrinsics const& k = p_frame.intrinsics;
    cv::Mat sized;
    if (bgr.cols != int(k.width) || bgr.rows != int(k.height))
    {
        cv::resize(bgr,
                   sized,
                   cv::Size(int(k.width), int(k.height)),
                   0.0,
                   0.0,
                   cv::INTER_AREA);
    }
    else
    {
        sized = bgr;
    }
    p_frame.rgb.resize(k.width, k.height, robotik::PixelFormat::RGB8);
    // Write straight into the image of the frame (its rows are contiguous).
    cv::Mat rgb(
        int(k.height), int(k.width), CV_8UC3, p_frame.rgb.getBytes().data());
    cv::cvtColor(sized, rgb, cv::COLOR_BGR2RGB);
    return true;
}
