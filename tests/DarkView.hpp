// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DarkView.hpp
//! A view without a GPU whose cameras never give a picture: a sensed
//! scenario runs without OpenGL, and its detectors see nothing (a dark
//! room). For the tests of the perception without a camera image.
//!
//! @par Contract
//! - Promises: each camera of the feed that waits for pictures gets a source,
//!   which never has a picture.
//! - Expects: the view outlives the steps of the simulation (declare it
//!   first).
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

// ****************************************************************************
//! The view of a dark room: cameras without pictures.
// ****************************************************************************
class DarkView final
{
public:

    // -------------------------------------------------------------------------
    //! Gives a source without pictures to each camera of @p_feed that waits
    //! for some, as a view that attaches does.
    // -------------------------------------------------------------------------
    void attach(robotik::SceneFeed& p_feed)
    {
        for (robotik::SceneFeed::FedCamera const& fed : p_feed.getCameras())
        {
            if (fed.camera->getSource() == nullptr)
            {
                fed.camera->setSource(&m_dark);
            }
        }
    }

    // -------------------------------------------------------------------------
    //! Takes back the sources of the cameras of @p_feed, as a view that goes.
    // -------------------------------------------------------------------------
    void detach(robotik::SceneFeed& p_feed)
    {
        for (robotik::SceneFeed::FedCamera const& fed : p_feed.getCameras())
        {
            if (fed.camera->getSource() == &m_dark)
            {
                fed.camera->setSource(nullptr);
            }
        }
    }

private:

    //! A source that never has a picture.
    struct Dark final: public robotik::FrameSource
    {
        bool capture(robotik::Camera const& /*p_camera*/,
                     robotik::CameraFrame& /*p_frame*/) noexcept override
        {
            return false;
        }
    };

    Dark m_dark;
};
