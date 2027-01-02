// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedGreeter.hpp
//! The motors and the camera of the robot of lesson 27, which fail when asked.
//!
//! Look at how each one says its fault: the driver gives the motor that is too
//! hot, and the camera gives no new picture.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"

#include <algorithm>

// ****************************************************************************
//! The motors: each joint goes to its target at 1.5 rad/s at most. The one of
//! the shoulder can be too hot.
// ****************************************************************************
class Motors final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    //! Heats the motor of the shoulder, or lets it cool.
    void heat(bool p_hot)
    {
        m_hot = p_hot;
    }

    // -----------------------------------------------------------------------------
    void attach(robotik::RobotIo& p_io) override
    {
        m_shoulder = p_io.requireRevolute("shoulder");
    }

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    void write(robotik::RobotIo&, robotik::Seconds p_dt) noexcept override
    {
        m_dt = p_dt.value();
    }

    // -----------------------------------------------------------------------------
    // The fault is said for one motor. `health` would say that the whole robot is
    // lost, and its voice and its neck would stop too.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (robotik::JointId id = 0; id < p_io.countJoints(); ++id)
        {
            double const angle = p_io.position(id);
            double step = 0.0;
            if (robotik::isPositionMode(p_io.mode(id)))
            {
                double const most = 1.5 * m_dt;
                step = std::clamp(p_io.target(id) - angle, -most, most);
            }
            p_io.measureJoint(id, angle + step, m_dt > 0.0 ? step / m_dt : 0.0);
        }
        p_io.measureFault(m_shoulder.id(), m_hot ? "too hot" : "");
    }

private:

    robotik::Revolute m_shoulder; //!< Joint of the motor that heats.
    double m_dt = 0.0;            //!< Duration of the period (s).
    bool m_hot = false;           //!< True while the motor is too hot.
};

// ****************************************************************************
//! The camera driver. It gives a grey picture, or none when it is frozen.
// ****************************************************************************
class Pictures final: public robotik::FrameSource
{
public:

    // -----------------------------------------------------------------------------
    //! Stops the pictures, or starts them again.
    void freeze(bool p_frozen)
    {
        m_frozen = p_frozen;
    }

    // -----------------------------------------------------------------------------
    // False says that there is no new picture: the camera keeps the last one, with
    // its time. Never give an old picture as a new one.
    bool capture(robotik::Camera const&,
                 robotik::CameraFrame& p_frame) noexcept override
    {
        if (!m_frozen)
        {
            p_frame.rgb.resize(p_frame.intrinsics.width,
                               p_frame.intrinsics.height,
                               robotik::PixelFormat::RGB8);
        }
        return !m_frozen;
    }

private:

    bool m_frozen = false;
};
