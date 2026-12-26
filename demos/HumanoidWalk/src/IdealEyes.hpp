// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file IdealEyes.hpp
//! Finds the cups without a neural network: by geometry, from the truth of
//! the simulator.
//!
//! The web page has no ONNX Runtime, so no YOLOX. The robot must still look
//! for the cups: walk to a table, look, not find, search elsewhere. These eyes
//! keep what matters for that: the robot sees a cup only when it is in the
//! picture and near enough. They never miss a cup that is there, so they say
//! nothing about the network.
//!
//! @par Contract
//! - Promises: a cup outside the picture, or smaller in it than
//!   @ref IdealEyes::Settings::smallest pixels, is not seen.
//! - Expects: a simulation; it reads the truth, as a mock of a detector does.
//! - Limits: nothing hides a cup: the walls of the house are drawn only.
//! - Errors: none.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Perception/CameraDetector.hpp"
#include "RobotIK/Simulation/Cell/RoboticCell.hpp"

#include <string>
#include <vector>

// ****************************************************************************
//! Detections of the cups the camera would see (see the file comment). It is
//! also the source of the camera: a picture without pixels, so that nothing
//! is drawn for it.
//!
//! @code
//! auto& eyes = pipeline.add<IdealEyes>(mission.cell(), cups);
//! camera.setSource(&eyes);
//! @endcode
// ****************************************************************************
class IdealEyes final: public robotik::CameraDetector,
                       public robotik::FrameSource
{
public:

    struct Settings
    {
        //! Smallest height of a cup seen (px): what YOLOX nano misses.
        double smallest = 40.0;
        //! Half the sides of a cup.
        robotik::Vector3 half{ 0.025, 0.025, 0.07 };
    };

    //! @param p_cell Where the cups are; it outlives this object.
    //! @param p_cups Entity ids of the cups.
    IdealEyes(robotik::RoboticCell const& p_cell,
              std::vector<std::string> p_cups);

    void detect(robotik::CameraFrame const& p_frame,
                robotik::Detections& p_detections) override;

    //! A picture without pixels: its pose and its time are enough.
    bool capture(robotik::Camera const& /*p_camera*/,
                 robotik::CameraFrame& /*p_frame*/) noexcept override
    {
        return true;
    }

private:

    robotik::RoboticCell const& m_cell;
    std::vector<std::string> m_cups;
    Settings m_settings;
};
