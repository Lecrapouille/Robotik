// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MainLoop.hpp"

#include "App.hpp"
#include "Browser.hpp"
#include "SimFrame.hpp"
#include "Ui.hpp"
#include "Window.hpp"

#include "Compages/GPU/RenderPass.hpp"
#include "Compages/World/Controllers/ViewFrame.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <algorithm>
#include <iostream>

#if defined(__EMSCRIPTEN__) && !defined(EXAEQUOS)
#    include <emscripten.h>
#endif

// -----------------------------------------------------------------------------
//! True once the run reached the time of a picture asked on the command
//! line, or ended before it.
static bool isPictureDue(App const& p_app)
{
    return p_app.simulation &&
           (p_app.simulation->time().value() >= p_app.screenshot_at ||
            p_app.simulation->finished());
}

// -----------------------------------------------------------------------------
//! Advances the simulation by the wall time of the frame, then draws its 3D
//! view into @c App::view (when the Scene panel gave it a size). Runs even
//! when the Scene panel is hidden: the run goes on.
static void stepAndDrawScene(App& p_app, Window const& p_window, float p_elapsed)
{
    // Step: the simulation moves as much as the pace allows (zero while
    // paused). It may close itself (load error after a replay).
    double const before = p_app.simulation->time().value();
    p_app.advance(robotik::Seconds(p_elapsed));
    if (!p_app.simulation)
    {
        return;
    }

    // Two clocks: the routines and the clips of the people see the time the
    // simulation moved (nothing while paused), the camera rig the wall time.
    double const now = p_app.simulation->time().value();
    compages::si::Seconds const simulated(std::max(0.0, now - before));
    p_app.scene_view->update(robotik::Seconds(now),
                             viewFrame(p_app,
                                       p_window,
                                       simulated,
                                       compages::si::Seconds(p_elapsed),
                                       compages::si::Seconds(now)));

    // Draw: only into a picture of a visible panel.
    if (p_app.view.valid())
    {
        if (robotik::Result<void> drawn = p_app.scene_view->render(p_app.view);
            !drawn)
        {
            std::cerr << drawn.error() << '\n';
        }
    }
}

// -----------------------------------------------------------------------------
//! Draws the model of the Asset tab of Files, in its own world, when the tab
//! is shown this frame. Nothing pauses a preview: its two clocks are the
//! wall clock.
static void drawAssetPreview(App& p_app,
                             Window const& p_window,
                             float p_elapsed,
                             float p_total)
{
    AssetPreview& preview = p_app.ui.asset_preview;
    ModelView* model = preview.model.get();
    if (model == nullptr || !preview.visible || preview.show_text ||
        !model->target.valid())
    {
        return;
    }
    model->world->update(viewFrame(model->target,
                                   model->area,
                                   p_window,
                                   compages::si::Seconds(p_elapsed),
                                   compages::si::Seconds(p_elapsed),
                                   compages::si::Seconds(p_total)));
    model->scene->render(model->camera, model->target);
    model->rendered = true;
}

// -----------------------------------------------------------------------------
//! --screenshot: saves the 3D view once the run reached the asked time, then
//! closes the window.
static void saveScenePictureIfDue(App& p_app, Window const& p_window)
{
    if (p_app.screenshot.empty() || !p_app.view.valid() || !isPictureDue(p_app))
    {
        return;
    }
    compages::Status const saved = p_app.view.saveColor(p_app.screenshot);
    if (saved)
    {
        std::cerr << "wrote " << p_app.screenshot.string() << '\n';
        // In a browser page: the picture goes to the downloads.
        robotik::download(p_app.screenshot.string());
    }
    else
    {
        std::cerr << saved.error() << '\n';
    }
    p_app.screenshot.clear();
    glfwSetWindowShouldClose(p_window.handle, GLFW_TRUE);
}

// -----------------------------------------------------------------------------
//! --screenshot-ui: saves the whole window once the run reached the asked
//! time, then closes it. Waits 30 frames first: the docks need a few frames
//! to get their sizes.
static void saveWindowPictureIfDue(App& p_app,
                                   Window const& p_window,
                                   int p_width,
                                   int p_height)
{
    if (p_app.screenshot_ui.empty() || ImGui::GetFrameCount() <= 30 ||
        (p_app.simulation && !isPictureDue(p_app)))
    {
        return;
    }
    bool const saved = saveWindowPng(p_app.screenshot_ui, p_width, p_height);
    std::cerr << (saved ? "wrote " : "could not write ")
              << p_app.screenshot_ui.string() << '\n';
    p_app.screenshot_ui.clear();
    glfwSetWindowShouldClose(p_window.handle, GLFW_TRUE);
}

// -----------------------------------------------------------------------------
void runMainLoop(Window& p_window, App& p_app)
{
    double last = glfwGetTime();
    float total = 0.0F;

    while (glfwWindowShouldClose(p_window.handle) == GLFW_FALSE)
    {
        // Events: the mouse, the keys, a close asked by a panel or by the
        // other simulator. H goes to the plugin (its help).
        p_window.beginInputFrame();
        glfwPollEvents();
        if (p_app.close_requested)
        {
            glfwSetWindowShouldClose(p_window.handle, GLFW_TRUE);
        }
        if (!ImGui::GetIO().WantTextInput &&
            ImGui::IsKeyPressed(ImGuiKey_H, false))
        {
            p_app.plugins.publishKey('H');
        }

        // Wall time of the frame.
        double const now = glfwGetTime();
        float const elapsed = static_cast<float>(now - last);
        last = now;
        total += elapsed;

        // Panels: they read the state of the previous step and queue the
        // actions of the operator (play, load, faults...).
        updatePanelLayout(p_app);
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        drawPanels(p_app);

        // The run and the 3D pictures shown by the panels at the next frame.
        if (p_window.device_ready && p_app.simulation)
        {
            stepAndDrawScene(p_app, p_window, elapsed);
        }
        drawAssetPreview(p_app, p_window, elapsed, total);
        saveScenePictureIfDue(p_app, p_window);

        // The window: clear it, then draw the panels over it.
        ImGui::Render();
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(p_window.handle, &width, &height);
        if (p_window.device_ready)
        {
            compages::gpu::RenderPass pass(compages::gpu::PassDesc{
                .width = static_cast<std::uint32_t>(width),
                .height = static_cast<std::uint32_t>(height),
                .color = { 0.05F, 0.05F, 0.06F, 1.0F } });
        }
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        saveWindowPictureIfDue(p_app, p_window, width, height);
        glfwSwapBuffers(p_window.handle);

#if defined(__EMSCRIPTEN__) && !defined(EXAEQUOS)
        // In a browser page: give the hand back to the page (ASYNCIFY).
        emscripten_sleep(0);
#endif
    }
    shutdownPanelSettings(p_app);
}
