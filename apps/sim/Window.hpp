// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

struct GLFWwindow;

// ****************************************************************************
//! GLFW window, OpenGL 4.5 via Compages GPU, and Dear ImGui (docking).
//!
//! Why not robotik::Viewer: the Viewer window draws one 3D scene over the
//! whole window and has no panels. The simulator draws its 3D views into
//! pictures shown inside ImGui panels, and needs ImGui, the browser build
//! and vertical sync. Both use the same RenderedScene to draw the robots.
// ****************************************************************************
struct Window
{
    GLFWwindow* handle = nullptr;
    //! What open() started, so the destructor stops only that.
    bool glfw_ready = false;
    //! The GPU layer started: without it (a browser without WebGL 2) the
    //! panels open without 3D views.
    bool device_ready = false;
    bool imgui_ready = false;

    //! @return False when there is no window or no OpenGL 4.5.
    bool open();
    ~Window();

    //! Scroll accumulated since the last beginInputFrame() (GLFW y
    //! offset).
    [[nodiscard]] float scroll() const
    {
        return m_scroll;
    }

    //! Call once per frame after glfwPollEvents().
    void beginInputFrame();

private:

    static void onScroll(GLFWwindow* p_window, double p_x, double p_y);

    float m_scroll = 0.0F;
};
