// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"

#include <opencv2/core.hpp>

#include <filesystem>

namespace cv
{
class FaceDetectorYN;
}

// ****************************************************************************
//! Finds the largest face in the image and tells where it is: a detection
//! labelled @c face, with a 3D point in the optical frame.
//!
//! YuNet (MIT, OpenCV Zoo) finds the faces; OpenCV runs it (dnn), so no
//! other inference library is needed. A webcam has no depth: the distance
//! comes from the width of the face in the image, as a face is about
//! @ref Settings::face_width wide (pinhole model: distance = fx * width /
//! pixels). The point is the ray through the center of the face, at that
//! distance. The mission folds it into the belief @c face.
//!
//! @code
//! p_mission.perception().add<FaceDetector>(model, FaceDetector::Settings{});
//! // ... later, in act():
//! if (robotik::WorldObject const* face = p_context.beliefs.find("face"))
//!     lookAt(face->position);
//! @endcode
// ****************************************************************************
class FaceDetector final: public robotik::CameraDetector
{
public:

    struct Settings
    {
        float threshold = 0.7F; //!< Smallest score of a face.
        //! Width of a face (m), to guess the distance from the image.
        robotik::Length face_width{ 0.15 };
        //! Time between two searches (s): YuNet takes a few milliseconds of
        //! a core on a 640 x 480 image.
        robotik::Seconds period{ 0.1 };
    };

    //! @param p_model The file of YuNet (face_detection_yunet_2023mar.onnx).
    FaceDetector(std::filesystem::path const& p_model, Settings p_settings);
    ~FaceDetector() override;

    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override;

    //! Forgets the time of the last search (a new run).
    void reset();

private:

    //! YuNet, run by OpenCV (cv::Ptr is a std::shared_ptr).
    cv::Ptr<cv::FaceDetectorYN> m_yunet;
    Settings m_settings;
    //! Time of the last search.
    robotik::Seconds m_last{ -1e9 };
};
