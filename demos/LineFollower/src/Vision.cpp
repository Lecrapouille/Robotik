// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "Vision.hpp"

#include "apriltag.h"
#include "apriltag_pose.h"
#include "tag36h11.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>

#define LINE_BAND_TOP 0.70
#define LINE_BAND_BOTTOM 0.98
#define LINE_THRESHOLD 80
#define LINE_MIN_AREA 40
#define LINE_TRACKING_PX 60.0
#define TAG_MARGIN_SCALE 0.01F
#define TAG_MIN_MARGIN 40.0F
#define TAG_MIN_SIDE_PX 18.0
#define TAG_HAMMING_BITS 1
#define TAG_MAX_DISTANCE_M 1.5
// The second pose must explain the corners this many times worse.
#define TAG_MIN_AMBIGUITY 1.5

// -----------------------------------------------------------------------------
//! Both OpenCV pipelines expect a non-empty image with three colour channels.
static bool isRgbFrame(robotik::CameraFrame const& p_frame)
{
    return p_frame.rgb.getFormat() == robotik::PixelFormat::RGB8 &&
           !p_frame.rgb.isEmpty();
}

// -----------------------------------------------------------------------------
//! Wraps the RGB8 image without copying it.
static cv::Mat wrap(robotik::Image const& p_image)
{
    return cv::Mat(static_cast<int>(p_image.getHeight()),
                   static_cast<int>(p_image.getWidth()),
                   CV_8UC3,
                   const_cast<std::uint8_t*>(p_image.getBytes().data()),
                   p_image.getStride());
}

// -----------------------------------------------------------------------------
AprilTagDetector::AprilTagDetector(robotik::Length p_tag_size)
    : m_tag_size(p_tag_size),
      m_family(tag36h11_create()),
      m_detector(apriltag_detector_create())
{
    apriltag_detector_add_family_bits(m_detector, m_family, TAG_HAMMING_BITS);
    m_detector->quad_decimate = 1.0F;
    m_detector->nthreads = 1;
}

// -----------------------------------------------------------------------------
AprilTagDetector::~AprilTagDetector()
{
    apriltag_detector_destroy(m_detector);
    tag36h11_destroy(m_family);
}

// -----------------------------------------------------------------------------
//! The columns of the rotation matrix are the tag axes in the optical frame.
static robotik::Pose opticalPose(apriltag_pose_t const& p_pose)
{
    auto r = [&p_pose](int p_row, int p_col)
    { return MATD_EL(p_pose.R, p_row, p_col); };
    return robotik::Pose{
        { MATD_EL(p_pose.t, 0, 0), MATD_EL(p_pose.t, 1, 0), MATD_EL(p_pose.t, 2, 0) },
        robotik::Quaternion::fromBasis({ r(0, 0), r(1, 0), r(2, 0) },
                                       { r(0, 1), r(1, 1), r(2, 1) },
                                       { r(0, 2), r(1, 2), r(2, 2) }) };
}

// -----------------------------------------------------------------------------
//! Keep the lower-error pose only when it is distinct and within sensor range.
static std::optional<robotik::Pose> estimatePose(
    apriltag_detection_t& p_tag,
    robotik::Length p_size,
    robotik::CameraIntrinsics const& p_camera)
{
    apriltag_detection_info_t info{ &p_tag, p_size.value(),
                                    p_camera.fx, p_camera.fy,
                                    p_camera.cx, p_camera.cy };

    // The solver can return a second orientation for the same four corners.
    double err1 = 0.0;
    double err2 = 0.0;
    apriltag_pose_t first{};
    apriltag_pose_t second{};
    estimate_tag_pose_orthogonal_iteration(
        &info, &err1, &first, &err2, &second, 50);

    // Own each matrix before any rejection. The second pose can be absent.
    using Matrix = std::unique_ptr<matd_t, decltype(&matd_destroy)>;
    Matrix const r1(first.R, matd_destroy), t1(first.t, matd_destroy);
    Matrix const r2(second.R, matd_destroy), t2(second.t, matd_destroy);
    if (!r1 || !t1)
    {
        return std::nullopt;
    }
    if (r2 && t2 && std::max(err1, err2) < TAG_MIN_AMBIGUITY * std::min(err1, err2))
    {
        return std::nullopt;
    }

    // Reject distant markers before converting the rotation to a quaternion.
    auto const& pose = r2 && t2 && err2 < err1 ? second : first;
    double const distance = std::hypot(MATD_EL(pose.t, 0, 0),
                                       MATD_EL(pose.t, 1, 0),
                                       MATD_EL(pose.t, 2, 0));
    if (distance > TAG_MAX_DISTANCE_M)
    {
        return std::nullopt;
    }
    return opticalPose(pose);
}

// -----------------------------------------------------------------------------
//! Report both the image bounds and the pose of an accepted tag.
static robotik::Detection tagDetection(apriltag_detection_t const& p_tag,
                                       robotik::Pose const& p_pose)
{
    robotik::Detection detection;
    detection.label = "tag36h11";
    detection.id = p_tag.id;
    detection.confidence =
        std::clamp(p_tag.decision_margin * TAG_MARGIN_SCALE, 0.0F, 1.0F);
    detection.center = { static_cast<float>(p_tag.c[0]),
                         static_cast<float>(p_tag.c[1]) };
    double x0 = p_tag.p[0][0], x1 = x0, y0 = p_tag.p[0][1], y1 = y0;
    for (auto const& corner : p_tag.p)
    {
        x0 = std::min(x0, corner[0]);
        x1 = std::max(x1, corner[0]);
        y0 = std::min(y0, corner[1]);
        y1 = std::max(y1, corner[1]);
    }
    detection.box = { static_cast<int>(x0),
                      static_cast<int>(y0),
                      static_cast<int>(x1),
                      static_cast<int>(y1) };
    detection.pose = p_pose;
    return detection;
}

// -----------------------------------------------------------------------------
void AprilTagDetector::detect(robotik::CameraFrame const& p_frame,
                              robotik::Detections& p_detections)
{
    if (!isRgbFrame(p_frame))
    {
        return;
    }
    cv::cvtColor(wrap(p_frame.rgb), m_gray, cv::COLOR_RGB2GRAY);
    image_u8_t image{ m_gray.cols,
                      m_gray.rows,
                      static_cast<int32_t>(m_gray.step[0]),
                      m_gray.data };
    // Keep ownership across the whole loop, including allocation failures.
    std::unique_ptr<zarray_t, decltype(&apriltag_detections_destroy)> found(
        apriltag_detector_detect(m_detector, &image), apriltag_detections_destroy);
    if (!found)
    {
        return;
    }

    for (int i = 0; i < zarray_size(found.get()); ++i)
    {
        apriltag_detection_t* tag = nullptr;
        zarray_get(found.get(), i, &tag);

        // A small or poorly decoded tag does not justify a pose solve.
        double const side = std::hypot(tag->p[0][0] - tag->p[1][0],
                                       tag->p[0][1] - tag->p[1][1]);
        if (tag->decision_margin < TAG_MIN_MARGIN || side < TAG_MIN_SIDE_PX)
        {
            continue;
        }
        if (auto pose = estimatePose(*tag, m_tag_size, p_frame.intrinsics))
        {
            p_detections.items.push_back(tagDetection(*tag, *pose));
        }
    }
}

// -----------------------------------------------------------------------------
void LineDetector::detect(robotik::CameraFrame const& p_frame,
                          robotik::Detections& p_detections)
{
    if (!isRgbFrame(p_frame))
    {
        return;
    }
    cv::Mat const rgb = wrap(p_frame.rgb);
    int const top = static_cast<int>(LINE_BAND_TOP * rgb.rows);
    int const bottom = static_cast<int>(LINE_BAND_BOTTOM * rgb.rows);
    cv::cvtColor(rgb.rowRange(top, bottom), m_gray, cv::COLOR_RGB2GRAY);
    cv::threshold(m_gray, m_mask, LINE_THRESHOLD, 255, cv::THRESH_BINARY_INV);
    int const count = cv::connectedComponentsWithStats(
        m_mask, m_labels, m_stats, m_centroids, 8);

    double const reference = m_last_x >= 0.0 ? m_last_x : 0.5 * rgb.cols;
    int best = -1;
    double best_distance = 0.0;
    for (int label = 1; label < count; ++label)
    {
        if (m_stats.at<int>(label, cv::CC_STAT_AREA) < LINE_MIN_AREA)
        {
            continue;
        }
        double const distance =
            std::abs(m_centroids.at<double>(label, 0) - reference);
        if (best < 0 || distance < best_distance)
        {
            best = label;
            best_distance = distance;
        }
    }
    if (best < 0 || (m_last_x >= 0.0 && best_distance > LINE_TRACKING_PX))
    {
        m_last_x = -1.0;
        return;
    }
    m_last_x = m_centroids.at<double>(best, 0);

    robotik::Detection detection;
    detection.label = "line";
    detection.confidence = 1.0F;
    detection.center = { static_cast<float>(m_last_x),
                         static_cast<float>(top +
                                            m_centroids.at<double>(best, 1)) };
    int const x = m_stats.at<int>(best, cv::CC_STAT_LEFT);
    int const y = top + m_stats.at<int>(best, cv::CC_STAT_TOP);
    detection.box = { x,
                      y,
                      x + m_stats.at<int>(best, cv::CC_STAT_WIDTH) - 1,
                      y + m_stats.at<int>(best, cv::CC_STAT_HEIGHT) - 1 };
    p_detections.items.push_back(std::move(detection));
}
