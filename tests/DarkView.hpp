// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DarkView.hpp
//! A view without a GPU whose cameras never give a picture: a sensed
//! scenario opens without OpenGL, and its detectors see nothing (a dark
//! room). For the tests of the perception without a camera image.
//!
//! @par Contract
//! - Promises: each camera of the simulation gets a source, which never has
//!   a picture; the models load without meshes.
//! - Expects: nothing.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Scene/SceneView.hpp"

#include "Compages/World/Import/UrdfLoader.hpp"

#include <memory>
#include <stdexcept>

// ****************************************************************************
//! The view of a dark room: cameras without pictures.
// ****************************************************************************
class DarkView final: public robotik::SceneView
{
public:

    // -------------------------------------------------------------------------
    //! @return A maker of dark views, for StandaloneSimulation::open.
    // -------------------------------------------------------------------------
    static robotik::ViewMaker maker()
    {
        return [](compages::world::World&)
        { return std::unique_ptr<robotik::SceneView>(std::make_unique<DarkView>()); };
    }

    compages::world::Entity loadRobot(compages::world::World& p_world,
                                      std::filesystem::path const& p_urdf) override
    {
        auto loaded = compages::world::loadUrdf(p_world, p_urdf);
        if (!loaded)
        {
            throw std::runtime_error(loaded.error());
        }
        return loaded.value();
    }

    robotik::FrameSource* makeFrameSource(robotik::Camera& /*p_camera*/,
                                          compages::world::Entity /*p_link*/) override
    {
        return &m_dark;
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
