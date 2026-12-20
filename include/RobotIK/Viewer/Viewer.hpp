// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// ****************************************************************************
//! @file Viewer.hpp
//! A window that shows a simulation in 3D, for a program of a few lines:
//! no panels, the mouse turns the camera around the robots.
//!
//! robotik-sim is the full simulator, with its panels (ImGui); this window
//! is for a program that runs its own loop (a C++ test bench, a Python
//! script through PyRobotIK) and only wants to see the robots move.
//!
//! @par Contract
//! - Promises: the window shows the same scene as robotik-sim
//!   (@ref robotik::RenderedScene). The left button turns the camera, the
//!   right button moves it, the wheel brings it closer.
//! - Expects: one window per program, opened before the simulation, and the
//!   simulation stepped on the thread that opened it (the context of the
//!   window is current there). The simulation is destroyed before the
//!   window.
//! - Errors: @ref robotik::Viewer::open returns why the window could not be
//!   opened (no screen, no OpenGL 4.5).
//! - Not real time: it waits for the screen (one picture per refresh of the
//!   screen) and allocates; it runs on the host, not on the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Viewer/Mosaic.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace robotik
{

// ****************************************************************************
//! A window (GLFW) with an OpenGL context, that draws one
//! @ref robotik::RenderedScene, or a grid of them (@ref robotik::Mosaic).
//!
//! How: @ref open makes the window; @ref makeView gives the maker of the
//! view to the simulation when it is opened; @ref draw, called by the loop
//! of the program, moves the camera with the mouse, draws the scene and
//! shows it. The program keeps the pace: the window adds no clock.
//!
//! Limits: one window per program; no panel, no text (no number on the
//! tiles of a grid).
//!
//! @code
//! ROBOTIK_TRY_LET(viewer, robotik::Viewer::open({ .title = "pick" }));
//! ROBOTIK_TRY_LET(run, robotik::StandaloneSimulation::openPlugin(
//!     file, { .view = viewer.makeView() }));
//! while (viewer.isOpen() && !run.simulation().finished())
//! {
//!     run.step(robotik::Seconds(0.01));
//!     viewer.draw(run.simulation().time());
//! }
//! @endcode
// ****************************************************************************
class Viewer final
{
public:

    // *************************************************************************
    //! The window to open.
    // *************************************************************************
    struct Options
    {
        //! The title of the window.
        std::string title = "RobotIK";
        //! The size of the window, in screen pixels.
        std::uint32_t width = 1280;
        std::uint32_t height = 720;
        //! What the view does (robot cameras, font of the bubbles).
        RenderedScene::Options view{};
        //! The tiles: 1 x 1 shows one simulation; 4 x 4 the first 16
        //! copies of a learning pool, side by side.
        Mosaic::Grid grid{};
        //! True: @ref draw waits for the next refresh of the screen, and
        //! paces a loop that draws after each step. False: it shows the
        //! picture at once, for a caller that keeps its own pace (the C
        //! interface). Under Wayland, the desktop gives no refresh to a
        //! window it does not show (another workspace, a locked screen):
        //! with true, @ref draw then waits until the window is shown again.
        bool vsync = true;
    };

    // -------------------------------------------------------------------------
    //! Opens the window, makes its OpenGL context current on this thread and
    //! starts the GPU layer of Compages on it.
    //! @return The window, or why it could not be opened.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<Viewer> open(Options p_options);

    // -------------------------------------------------------------------------
    //! The maker of the view, to give to the simulation when it is opened
    //! (@c StandaloneSimulation::open, @c PluginSetup::view). Each call
    //! fills the next tile of the grid (@ref Mosaic::maker); the
    //! simulations own their view: call @ref draw only while they live, or
    //! forget them first (@ref getMosaic). With one tile, a simulation
    //! opened again with this maker replaces the last one.
    // -------------------------------------------------------------------------
    [[nodiscard]] ViewMaker makeView();

    // -------------------------------------------------------------------------
    //! One picture: reads the mouse and the keyboard, moves the scene to the
    //! time of the simulation, draws it and shows it. Waits for the next
    //! refresh of the screen when @ref Options::vsync is true.
    //! @param p_now The time of the simulation: the clips of the people
    //!   play for the time it moved (nothing while it is paused).
    //! @return False when the GPU failed (the error is written once on the
    //!   standard error) or the window was closed.
    // -------------------------------------------------------------------------
    bool draw(Seconds p_now);

    Viewer(Viewer&&) noexcept;
    Viewer& operator=(Viewer&&) noexcept;
    Viewer(Viewer const&) = delete;
    Viewer& operator=(Viewer const&) = delete;
    ~Viewer();

    //! @return False once the user closed the window.
    [[nodiscard]] bool isOpen() const;

    //! @return The scenes drawn, one per tile: @c getMosaic().getScene(0)
    //!   is the view of a single simulation; @c forget() before the
    //!   simulations close, when the window stays open.
    [[nodiscard]] Mosaic& getMosaic();

private:

    struct Impl;

    Viewer();

    //! The window, its state and the view; null once moved.
    std::unique_ptr<Impl> m_impl;
};

} // namespace robotik
