// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// @file FlyView.hpp
// Compages window for one fly.
//
// The brain never calls this. The chase camera follows the thorax. Each eye
// link carries a camera, drawn in a corner of the window.

#pragma once

#include "FlyEnvironment.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <memory>

// ****************************************************************************
//! Shows the fly model, arena, eye sensor beams and eye camera images in one
//! window.
// ****************************************************************************
class FlyView: private compages::NotCopiable
{
public:

    // ------------------------------------------------------------------------
    //! Keeps the scenario. The window opens in @ref open.
    // ------------------------------------------------------------------------
    explicit FlyView(FlyScenario const& p_scenario);

    // ------------------------------------------------------------------------
    //! Closes the window if @ref open succeeded.
    // ------------------------------------------------------------------------
    ~FlyView();

    // ------------------------------------------------------------------------
    //! Create the graphics window, fly model and eye cameras.
    //! @return false when the window could not be opened.
    // ------------------------------------------------------------------------
    bool open();

    // ------------------------------------------------------------------------
    //! Update the fly model, sensor beams and cameras, then draw one image.
    //! @return false when the user has closed the window or pressed Escape.
    // ------------------------------------------------------------------------
    bool frame(FlyEnvironment const& p_environment);

private:

    bool openWindow();
    bool buildScene();
    void addArena();
    void addOverlays();

    //! GPU objects. Defined in the cpp so this header stays free of GLFW.
    struct Gpu;

    //! Scenario the meshes were built from.
    FlyScenario m_scenario;
    //! Empty until @ref open.
    std::unique_ptr<Gpu> m_gpu;
};
