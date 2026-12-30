// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MainLoop.hpp"

#include "App.hpp"
#include "UI/Browser.hpp"
#include "Display/SimFrame.hpp"
#include "UI/Ui.hpp"
#include "Display/Window.hpp"

#include "Compages/GPU/RenderPass.hpp"
#include "Compages/World/Controllers/ViewFrame.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <imgui_internal.h>

#include <algorithm>
#include <iostream>

#if defined(__EMSCRIPTEN__) && !defined(EXAEQUOS)
#    include <emscripten.h>
#endif

//! Seconds of full frame rate after the last input: the hover effects of
//! the panels and the inertia of the orbit camera end within it.
static constexpr double AWAKE_AFTER_INPUT_S = 1.0;

#if !defined(__EMSCRIPTEN__) || defined(EXAEQUOS)
//! Longest wait for an input while nothing moves: what changes by itself
//! (a language model that loads, a file written by another program) still
//! shows within this time.
static constexpr double IDLE_REFRESH_S = 0.25;

// -----------------------------------------------------------------------------
//! True when a frame shows nothing new until the operator does something:
//! paused (a plugin that owns the clock is paused too), no manual mode, no
//! other simulator that sets the pace, no picture to take. The window then
//! waits for an input instead of drawing 60 frames per second.
static bool isStill(App const& p_app)
{
    return !p_app.playing && !p_app.step_once && !p_app.teach.manual &&
           !p_app.external_session && p_app.screenshot.empty() &&
           p_app.screenshot_ui.empty();
}

// -----------------------------------------------------------------------------
//! True when ImGui received an input of the operator since its last frame:
//! a key, a click, a wheel, a focus change, or a move of the mouse over the
//! window. The backend reads the pointer at each frame while the window has
//! the focus, even over another window: such a move does not count, unless
//! a button is down (a drag).
static bool hasInput(GLFWwindow* p_window)
{
    bool const pointed =
        glfwGetWindowAttrib(p_window, GLFW_HOVERED) == GLFW_TRUE ||
        ImGui::IsAnyMouseDown();
    return std::ranges::any_of(
        ImGui::GetCurrentContext()->InputEventsQueue,
        [pointed](ImGuiInputEvent const& p_event)
        { return pointed || p_event.Type != ImGuiInputEventType_MousePos; });
}
#endif

// -----------------------------------------------------------------------------
//! Reads the inputs: at once while something moves, else waits for an input,
//! a new size of the window or a close, at most IDLE_REFRESH_S. The display
//! server sends events of its own after each frame (Wayland releases the
//! buffer): they end a wait of GLFW, so the wait goes on after them. A
//! browser page cannot wait: it always polls.
//! @return True when an input came, or something moves.
static bool pollInputs(GLFWwindow* p_window, App const& p_app, bool p_awake)
{
#if defined(__EMSCRIPTEN__) && !defined(EXAEQUOS)
    glfwPollEvents();
    (void)p_window;
    (void)p_app;
    (void)p_awake;
    return true;
#else
    if (!isStill(p_app))
    {
        glfwPollEvents();
        return true;
    }
    if (p_awake)
    {
        glfwPollEvents();
        return hasInput(p_window);
    }
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(p_window, &width, &height);
    double const until = glfwGetTime() + IDLE_REFRESH_S;
    for (double now = glfwGetTime(); now < until; now = glfwGetTime())
    {
        glfwWaitEventsTimeout(until - now);
        int new_width = 0;
        int new_height = 0;
        glfwGetFramebufferSize(p_window, &new_width, &new_height);
        if (hasInput(p_window) || new_width != width || new_height != height ||
            glfwWindowShouldClose(p_window) == GLFW_TRUE)
        {
            return true;
        }
    }
    return false;
#endif
}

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
    double awake_until = last + AWAKE_AFTER_INPUT_S;
    float total = 0.0F;

    while (glfwWindowShouldClose(p_window.handle) == GLFW_FALSE)
    {
        // Events: the mouse, the keys, a close asked by a panel or by the
        // other simulator. H goes to the plugin (its help). While nothing
        // moves, the loop sleeps until an input comes.
        p_window.beginInputFrame();
        if (pollInputs(p_window.handle, p_app, glfwGetTime() < awake_until))
        {
            awake_until = glfwGetTime() + AWAKE_AFTER_INPUT_S;
        }
        if (p_app.close_requested)
        {
            glfwSetWindowShouldClose(p_window.handle, GLFW_TRUE);
        }
        if (!ImGui::GetIO().WantTextInput &&
            ImGui::IsKeyPressed(ImGuiKey_H, false))
        {
            if (auto told = p_app.plugins.publishKey('H'); !told)
            {
                p_app.error = told.error();
            }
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
        // A menu or a panel of the plugin that failed in this frame.
        if (std::string failed = p_app.plugins.host().takeError();
            !failed.empty())
        {
            p_app.error = std::move(failed);
        }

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
