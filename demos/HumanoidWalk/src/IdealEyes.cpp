// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "IdealEyes.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <optional>
#include <utility>

// -----------------------------------------------------------------------------
IdealEyes::IdealEyes(robotik::RoboticCell const& p_cell,
                     std::vector<std::string> p_cups)
    : m_cell(p_cell), m_cups(std::move(p_cups))
{
}

// -----------------------------------------------------------------------------
void IdealEyes::detect(robotik::CameraFrame const& p_frame,
                       robotik::Detections& p_detections)
{
    // The pose of a picture is in the frame of the robot.
    robotik::Pose const camera =
        m_cell.runtime().getTrueBase().pose * p_frame.pose;
    robotik::CameraIntrinsics const& lens = p_frame.intrinsics;
    for (std::string const& cup : m_cups)
    {
        robotik::Pose const pose = m_cell.requirePose(cup);
        double left = std::numeric_limits<double>::infinity();
        double top = left;
        double right = -left;
        double bottom = -left;
        bool whole = true;
        for (int corner = 0; corner < 8; ++corner)
        {
            robotik::Vector3 const side(
                (corner & 1) != 0 ? m_settings.half.x : -m_settings.half.x,
                (corner & 2) != 0 ? m_settings.half.y : -m_settings.half.y,
                (corner & 4) != 0 ? m_settings.half.z : -m_settings.half.z);
            std::optional<std::array<double, 2>> const pixel =
                lens.project(camera.inverse() * (pose * side));
            if (!pixel)
            {
                whole = false; // Behind the camera.
                break;
            }
            left = std::min(left, (*pixel)[0]);
            right = std::max(right, (*pixel)[0]);
            top = std::min(top, (*pixel)[1]);
            bottom = std::max(bottom, (*pixel)[1]);
        }
        if (!whole || left < 0.0 || top < 0.0 || right >= double(lens.width) ||
            bottom >= double(lens.height) ||
            std::max(right - left, bottom - top) < m_settings.smallest)
        {
            continue;
        }
        robotik::Detection detection;
        detection.label = cup;
        detection.confidence = 0.9F;
        detection.box = { int(left), int(top), int(right), int(bottom) };
        detection.center = { float(0.5 * (left + right)),
                             float(0.5 * (top + bottom)) };
        detection.position = camera.inverse() * pose.position;
        p_detections.items.push_back(std::move(detection));
    }
}
