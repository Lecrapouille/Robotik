// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <memory>

class UsbCamera;
class FaceDetector;

// ****************************************************************************
//! A real camera, no robot: the webcam of the scenario watch, fixed to the
//! cell, and a face detector. Nothing moves. LookLogic adds the arm.
//!
//! - setup: connects the webcam to the camera @c webcam of the world file
//!   (a camera with a source of its own: the simulator never draws it), and
//!   adds the face detector to the perception of the mission. Without a
//!   webcam the run goes on without images.
//! - reset: declares the belief @c face and its gate.
//! - measure: @c webcam.frames (images received), @c webcam.faces
//!   (faces seen).
// ****************************************************************************
class WatchLogic: public robotik::ScenarioLogic
{
public:

    WatchLogic();
    ~WatchLogic() override;

    // -------------------------------------------------------------------------
    //! Reads the parameters device, duration and face_gate. Finds the camera
    //! @c webcam of the world (on the cell or on a robot) and gives it the
    //! images of the USB webcam; the simulator then never draws it. If the
    //! device does not open, prints a message and the run goes on without
    //! images. Adds the face
    //! detector (YuNet) to the perception of the mission.
    //! @throws std::runtime_error when the world has no camera @c webcam.
    // -------------------------------------------------------------------------
    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* p_view) override;

    // -------------------------------------------------------------------------
    //! Declares the belief @c face (a prior 1 m in front, never seen), sets
    //! the gate of the beliefs to face_gate and clears the face detector.
    //! The seed is not used: nothing is random.
    // -------------------------------------------------------------------------
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;

    // -------------------------------------------------------------------------
    //! Publishes @c webcam.frames (images received from the webcam, 0
    //! without webcam) and @c webcam.faces (observations of the belief
    //! @c face).
    // -------------------------------------------------------------------------
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

    // -------------------------------------------------------------------------
    //! Ends the run with a success when the time reaches the parameter
    //! duration; never fails. Called only because the scenario has no
    //! behavior tree nor planner.
    // -------------------------------------------------------------------------
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override;

private:

    //! The real camera; null when it did not open.
    std::unique_ptr<UsbCamera> m_webcam;
    //! The face stage of the perception pipeline (owned by the mission).
    FaceDetector* m_faces = nullptr;
    //! When the run ends (the parameter duration).
    robotik::Seconds m_duration{ 120.0 };
    //! Largest move of the face between two images (the parameter face_gate).
    robotik::Length m_face_gate{ 3.0 };
};
