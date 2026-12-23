// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "Base.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "Track.hpp"

#include "RobotIK/Autonomy/Perception/Localization.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <array>
#include <cstdint>
#include <vector>

// AprilTag (tag36h11) printed flat on the floor, aligned with the map axes.
struct FloorTag
{
    int id = 0;
    robotik::Length x{ 0.0 };
    robotik::Length y{ 0.0 };
};

// Top-down picture of the floor: the track line and the tags, the map the
// camera sees.
class FloorMap
{
public:

    // @p_tag_size is the edge of the black square (m), as the pose estimation
    // expects it.
    FloorMap(Track const& p_track,
             std::vector<FloorTag> p_tags,
             robotik::Length p_tag_size,
             robotik::Length p_resolution = robotik::Length(0.004));

    // Color under a map point (bilinear).
    void
    sample(robotik::Length p_x, robotik::Length p_y, std::uint8_t* p_rgb) const;

    // Pixel coordinates of a map point in @ref image.
    [[nodiscard]] std::array<double, 2> pixel(robotik::Length p_x,
                                              robotik::Length p_y) const
    {
        return { ((p_x - m_x0) / m_resolution).value(),
                 ((m_y1 - p_y) / m_resolution).value() };
    }

    [[nodiscard]] robotik::Image const& image() const
    {
        return m_image;
    }

    // Tag frames in the map, in the convention of the AprilTag pose estimate.
    [[nodiscard]] std::vector<robotik::Landmark> const& landmarks() const
    {
        return m_landmarks;
    }

    [[nodiscard]] robotik::Length getTagSize() const
    {
        return m_tag_size;
    }

private:

    robotik::Length m_tag_size;
    robotik::Length m_resolution;
    robotik::Length m_x0;
    robotik::Length m_y1;
    robotik::Image m_image;
    std::vector<robotik::Landmark> m_landmarks;
};

// Simulated camera: casts each pixel ray onto the floor map. Plays the role
// of the renderer without a GPU, so the demo runs anywhere. It follows the
// true base of the robot (simulation only), whatever moves it.
class FloorCamera final: public robotik::FrameSource
{
public:

    FloorCamera(FloorMap const& p_floor, robotik::RobotRuntime const& p_base)
        : m_floor(p_floor), m_base(p_base)
    {
    }

    bool capture(robotik::Camera const& p_camera,
                 robotik::CameraFrame& p_frame) noexcept override;

private:

    FloorMap const& m_floor;
    robotik::RobotRuntime const& m_base;
    // Camera directions for each pixel, calculated once for each set of camera
    // settings.
    std::vector<robotik::Vector3> m_rays;
    std::uint32_t m_width = 0;
    std::uint32_t m_height = 0;
};
