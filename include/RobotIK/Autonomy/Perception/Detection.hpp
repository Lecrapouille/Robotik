// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Detection.hpp
//! Describes what an image reader found, before the robot adds it to its
//! knowledge of the world.
//!
//! A detection lives in image space and, at best, in the camera frame. Turning
//! it into robot or world coordinates is the job of @ref robotik::Beliefs or
//! of @ref robotik::localize, which use the camera pose stored next to the
//! detections.
//!
//! Why keep the image coordinates: a detection is what a detector saw at one
//! instant. The position in the world depends on where the camera was then,
//! so the conversion is done later, with the pose stored at the same time. A
//! wrong camera pose then gives a wrong belief, not a wrong detection.
//!
//! @par Contract
//! - Promises: plain data in image space and, at best, in the camera frame.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

//! The label of a detection that is a person: a person detector writes
//! it, @ref PersonTracker gives it a track id, and @ref Beliefs::update
//! makes it the belief @c person_<id>.
inline constexpr char const* PERSON_LABEL = "person";

// ****************************************************************************
//! One observation in an image.
//!
//! A colour detector gives the label, image box and centre. A depth camera adds
//! @ref position. A detector of printed reference markers adds @ref id and @ref
//! pose.
//!
//! @code
//! robotik::Detection seen;
//! seen.label = "red_cube";
//! seen.confidence = 0.9f;
//! seen.box = { 100, 80, 140, 120 };
//! seen.center = { 120.0f, 100.0f };
//! @endcode
// ****************************************************************************
struct Detection
{
    //! Class or object name (e.g. "red_cube", "tag36h11").
    std::string label;
    //! Id of the detected instance or reference marker when known; otherwise
    //! -1.
    int id = -1;
    //! CameraDetector confidence in [0, 1].
    float confidence = 0.0F;
    //! Bounding box in pixels, inclusive, top-left origin: x0, y0, x1, y1.
    std::array<int, 4> box{ 0, 0, 0, 0 };
    //! Image point standing for the detection (centroid), in pixels.
    std::array<float, 2> center{ 0.0F, 0.0F };
    //! 3D point in the optical frame (m), e.g. from depth.
    std::optional<Vector3> position;
    //! Position and direction relative to the camera, for example from a
    //! printed reference marker.
    std::optional<Pose> pose;
};

// ****************************************************************************
//! Detections of one frame with the camera geometry needed to lift them into
//! the robot frame.
//!
//! @code
//! robotik::Detections frame;
//! detector.detect(camera.frame(), frame);
//! if (robotik::Detection const* cube = frame.find("red_cube"))
//!     std::cout << "cube at pixel " << cube->center[0] << '\n';
//! beliefs.update(frame);
//! @endcode
// ****************************************************************************
struct Detections
{
    //! Everything seen in the frame.
    std::vector<Detection> items;
    //! Optical frame in the robot base frame at capture time.
    Pose camera;
    //! Name of the camera that took the picture (@c Measurement::frame).
    std::string camera_name;
    //! Lens model, to turn a pixel into a ray.
    CameraIntrinsics intrinsics;
    //! Capture time of the image.
    Seconds stamp{};
    //! Number of the camera frame, to spot a frame already processed.
    std::uint64_t sequence = 0;
};

// ------------------------------------------------------------------------
//! Finds a detection by its label.
//! @param p_label Label to look for.
//! @return First detection with @p_label, or null.
// ------------------------------------------------------------------------
[[nodiscard]] inline Detection const* findDetection(Detections const& p_detections, std::string_view p_label)
{
    for (Detection const& detection : p_detections.items)
    {
        if (detection.label == p_label)
        {
            return &detection;
        }
    }
    return nullptr;
}

} // namespace robotik
