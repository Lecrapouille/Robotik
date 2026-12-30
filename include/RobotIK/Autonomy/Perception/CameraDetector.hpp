// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file CameraDetector.hpp
//! Passes a camera image through a sequence of steps that find objects or
//! people.
//!
//! RobotIK knows what a @ref robotik::CameraDetector is, not which algorithms exist:
//! color blobs, AprilTag, YOLO or OpenCV detectors live in applications and
//! plug in here. Stages run in order on the same @ref robotik::Detections, so a
//! later stage can refine what an earlier one found (@ref
//! robotik::DepthEstimator adds 3D points).
//!
//! @par Contract
//! - Promises: stages run in order on the same detections.
//! - Expects: a detector does not keep the image after @c detect.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/Detection.hpp"

#include <concepts>
#include <memory>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! One perception stage: reads a frame, adds or refines detections.
//!
//! RobotIK runs the stages in order on each camera frame and gives the
//! result to the @ref Beliefs. A stage may find objects (colour, AprilTag,
//! a neural network) or refine what an earlier stage found (a depth, a 3D
//! point). Write one to plug your own vision; OpenCV or any library stays in
//! your plugin. A stage keeps no frame after @ref detect returns, and must
//! work on any image size: a headless run may give smaller frames, or none.
//!
//! @code
//! class BrightSpot final : public robotik::CameraDetector
//! {
//! public:
//!     void detect(robotik::CameraFrame const& p_frame,
//!                 robotik::Detections& p_detections) override
//!     {
//!         robotik::Detection spot;
//!         spot.label = "light";
//!         spot.confidence = 1.0f;
//!         // ... find the brightest pixel of p_frame, fill box and center
//!         p_detections.items.push_back(spot);
//!     }
//! };
//! @endcode
// ****************************************************************************
class CameraDetector
{
public:

    virtual ~CameraDetector() = default;

    // -------------------------------------------------------------------------
    //! Processes one frame.
    //! @param p_frame Image (and depth) of the camera.
    //! @param p_detections What the earlier stages found; append to it or
    //!   refine it.
    // -------------------------------------------------------------------------
    virtual void detect(CameraFrame const& p_frame,
                        Detections& p_detections) = 0;
};

// ****************************************************************************
//! Ordered list of stages producing one @ref Detections per frame.
//!
//! The output buffer is reused from frame to frame.
//!
//! Some stages remember the last pictures (a person tracker follows the boxes
//! from one to the next). Such a stage serves one camera: with several, give
//! each camera its own pipeline (@c Mission::perception(camera)).
//!
//! In a mission, nothing more to call: the mission runs the pipeline on each
//! new picture, after the robots moved. A program without a mission does it:
//!
//! @code
//! robotik::PerceptionPipeline pipeline;
//! auto& colors = pipeline.add<ColorDetector>();
//! colors.add("red_cube", {0.9f, 0.1f, 0.1f});
//! pipeline.add<robotik::DepthEstimator>();
//! robot.step(dt);                 // the camera takes a picture
//! beliefs.update(pipeline.process(camera.frame()));
//! @endcode
// ****************************************************************************
class PerceptionPipeline
{
public:

    // -------------------------------------------------------------------------
    //! Appends a stage built in place.
    //! @tparam T Concrete detector type.
    //! @param p_args Arguments of the constructor of @p T.
    //! @return The new stage, for configuration.
    // -------------------------------------------------------------------------
    template <std::derived_from<CameraDetector> T, typename... Args>
    T& add(Args&&... p_args)
    {
        auto stage = std::make_unique<T>(std::forward<Args>(p_args)...);
        T& reference = *stage;
        m_stages.push_back(std::move(stage));
        return reference;
    }

    // -------------------------------------------------------------------------
    //! Appends an existing stage.
    //! @param p_stage Stage to own.
    //! @return The stage.
    // -------------------------------------------------------------------------
    CameraDetector& add(std::unique_ptr<CameraDetector> p_stage)
    {
        m_stages.push_back(std::move(p_stage));
        return *m_stages.back();
    }

    // -------------------------------------------------------------------------
    //! Runs every stage on a frame, in order.
    //! @param p_frame Camera frame.
    //! @return Detections of this frame (valid until the next call).
    // -------------------------------------------------------------------------
    Detections const& process(CameraFrame const& p_frame);

    // -------------------------------------------------------------------------
    //! @return Output of the last @ref process, whatever the camera. With
    //!   several cameras, ask @c Mission::findDetections for one of them.
    // -------------------------------------------------------------------------
    [[nodiscard]] Detections const& detections() const
    {
        return m_detections;
    }

    // -------------------------------------------------------------------------
    //! @return True when the pipeline has no stage.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool empty() const
    {
        return m_stages.empty();
    }

    // -------------------------------------------------------------------------
    //! Drops the stages and the last output.
    // -------------------------------------------------------------------------
    void clear()
    {
        m_stages.clear();
        m_detections = {};
    }

private:

    //! Stages, in run order.
    std::vector<std::unique_ptr<CameraDetector>> m_stages;
    //! Output buffer, reused from frame to frame.
    Detections m_detections;
};

// ****************************************************************************
//! Gives a 3D point to detections from the depth image of an RGB-D camera:
//! median depth around the detection center. Put it after the detectors
//! that find the objects.
//!
//! @code
//! pipeline.add<ColorDetector>();
//! pipeline.add<robotik::DepthEstimator>(3); // 7x7 pixel window
//! @endcode
// ****************************************************************************
class DepthEstimator final: public CameraDetector
{
public:

    //! @param p_radius Half size in pixels of the sampled window.
    explicit DepthEstimator(int p_radius = 2) : m_radius(p_radius) {}

    //! Fills @c position of each detection that has a valid depth.
    void detect(CameraFrame const& p_frame, Detections& p_detections) override;

private:

    //! Half size in pixels of the sampled window.
    int m_radius;
    //! Depth values of the window, reused to compute the median.
    std::vector<float> m_samples;
};

} // namespace robotik
