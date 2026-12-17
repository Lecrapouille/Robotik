// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "FaceDetector.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/face.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

// -----------------------------------------------------------------------------
FaceDetector::FaceDetector(std::filesystem::path const& p_model,
                           Settings p_settings)
    : m_settings(p_settings)
{
    // The input size is set again at each image (setInputSize).
    m_yunet = cv::FaceDetectorYN::create(
        p_model.string(), "", cv::Size(320, 240), m_settings.threshold);
    if (m_yunet.empty())
    {
        throw std::runtime_error("cannot load the face detector " +
                                 p_model.string());
    }
}

// -----------------------------------------------------------------------------
FaceDetector::~FaceDetector() = default;

// -----------------------------------------------------------------------------
void FaceDetector::reset()
{
    m_last = robotik::Seconds(-1e9);
}

// -----------------------------------------------------------------------------
void FaceDetector::detect(robotik::CameraFrame const& p_frame,
                          robotik::Detections& p_detections)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.isEmpty() || image.getFormat() != robotik::PixelFormat::RGB8 ||
        p_frame.stamp - m_last < m_settings.period)
    {
        return;
    }
    m_last = p_frame.stamp;

    // Copy the pixels in BGR, the order YuNet was trained on. A cv::Mat
    // cannot view read-only pixels (its constructor takes a void*), so the
    // copy also swaps red and blue instead of a const_cast and cvtColor.
    int const width = int(image.getWidth());
    int const height = int(image.getHeight());
    cv::Mat bgr(height, width, CV_8UC3);
    auto const rgb = image.getBytes();
    std::uint8_t* out = bgr.ptr<std::uint8_t>();
    for (std::size_t i = 0; i + 2 < rgb.size(); i += 3)
    {
        out[i] = rgb[i + 2];
        out[i + 1] = rgb[i + 1];
        out[i + 2] = rgb[i];
    }
    m_yunet->setInputSize(cv::Size(width, height));
    cv::Mat faces; // one row per face: x, y, w, h, 5 points (x, y), score
    m_yunet->detect(bgr, faces);

    // The largest face: the person nearest to the camera.
    int best = -1;
    float best_width = 0.0F;
    for (int i = 0; i < faces.rows; ++i)
    {
        float const w = faces.at<float>(i, 2);
        if (w > best_width)
        {
            best_width = w;
            best = i;
        }
    }
    if (best < 0 || best_width < 1.0F)
    {
        return;
    }
    float const x = faces.at<float>(best, 0);
    float const y = faces.at<float>(best, 1);
    float const h = faces.at<float>(best, 3);

    robotik::Detection face;
    face.label = "face";
    face.confidence = faces.at<float>(best, 14);
    face.box = { int(x), int(y), int(x + best_width), int(y + h) };
    face.center = { x + 0.5F * best_width, y + 0.5F * h };
    // Pinhole model: a face of known width seen w pixels wide is at
    // fx * width / w. The ray through the center is a unit vector; its z
    // is the cosine with the optical axis.
    robotik::CameraIntrinsics const& k = p_frame.intrinsics;
    robotik::Vector3 const ray = k.getRay(face.center[0], face.center[1]);
    double const depth =
        k.fx * m_settings.face_width.value() / double(best_width);
    face.position = ray * (depth / std::max(ray.z, 1e-6));
    p_detections.items.push_back(std::move(face));
}
