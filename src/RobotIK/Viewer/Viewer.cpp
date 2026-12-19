// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


#include "RobotIK/Viewer/Viewer.hpp"

#include "Compages/GPU/Errors.hpp"
#include "Compages/GPU/GPU.hpp"
#include "Compages/GPU/RenderPass.hpp"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <iostream>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! The window and what one picture needs from the previous one.
// ****************************************************************************
struct Viewer::Impl
{
    // -------------------------------------------------------------------------
    ~Impl()
    {
        // The GPU objects are freed through the context of the window.
        if (started)
        {
            compages::gpu::shutdown();
        }
        if (window != nullptr)
        {
            glfwDestroyWindow(window);
        }
        if (glfw_ready)
        {
            glfwTerminate();
        }
    }

    // -------------------------------------------------------------------------
    //! The wheel moved since the last picture (GLFW gives it by a callback).
    static void onScroll(GLFWwindow* p_window, double /*p_x*/, double p_y)
    {
        auto* self = static_cast<Impl*>(glfwGetWindowUserPointer(p_window));
        if (self != nullptr)
        {
            self->scroll += static_cast<float>(p_y);
        }
    }

    // -------------------------------------------------------------------------
    //! The mouse and the keys of this picture, in the pixels of the
    //! framebuffer, origin at the bottom left (the convention of Compages).
    compages::world::ViewFrame readInput(int p_width, int p_height)
    {
        compages::world::ViewFrame frame;
        frame.width = static_cast<std::uint32_t>(p_width);
        frame.height = static_cast<std::uint32_t>(p_height);
        double const now = glfwGetTime();
        frame.wall_elapsed = compages::si::Seconds(last_wall < 0.0 ? 0.0 : now - last_wall);
        last_wall = now;

        double x = 0.0;
        double y = 0.0;
        glfwGetCursorPos(window, &x, &y);
        int window_width = 0;
        int window_height = 0;
        glfwGetWindowSize(window, &window_width, &window_height);
        float const sx = window_width > 0 ? float(p_width) / float(window_width) : 1.0F;
        float const sy = window_height > 0 ? float(p_height) / float(window_height) : 1.0F;
        compages::Vector2f const mouse(float(x) * sx, float(p_height) - float(y) * sy);
        frame.input.mouse = mouse;
        frame.input.mouse_delta = mouse_seen ? mouse - last_mouse : compages::Vector2f(0.0F, 0.0F);
        last_mouse = mouse;
        mouse_seen = true;
        frame.input.mouse_over = glfwGetWindowAttrib(window, GLFW_HOVERED) == GLFW_TRUE;
        frame.input.scroll = std::clamp(scroll, -1.0F, 1.0F);
        scroll = 0.0F;
        frame.input.mouse_left = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        frame.input.mouse_right = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        frame.input.mouse_middle =
            glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
        using compages::world::Key;
        constexpr std::pair<Key, int> KEYS[] = {
            { Key::W, GLFW_KEY_W }, { Key::A, GLFW_KEY_A },
            { Key::S, GLFW_KEY_S }, { Key::D, GLFW_KEY_D },
        };
        for (auto const& [key, code] : KEYS)
        {
            frame.input.set(key, glfwGetKey(window, code) == GLFW_PRESS);
        }
        return frame;
    }

    RenderedScene::Options view_options;
    GLFWwindow* window = nullptr;
    bool glfw_ready = false;
    bool started = false;
    //! The view made by the last simulation opened, owned by it.
    RenderedScene* view = nullptr;
    //! An error of the GPU was written: not again at each picture.
    bool failed = false;
    float scroll = 0.0F;
    double last_wall = -1.0;
    compages::Vector2f last_mouse{ 0.0F, 0.0F };
    bool mouse_seen = false;
};

// -----------------------------------------------------------------------------
Viewer::Viewer() : m_impl(std::make_unique<Impl>()) {}

Viewer::Viewer(Viewer&&) noexcept = default;
Viewer& Viewer::operator=(Viewer&&) noexcept = default;
Viewer::~Viewer() = default;

// -----------------------------------------------------------------------------
Result<Viewer> Viewer::open(Options p_options)
{
    Viewer viewer;
    Impl& impl = *viewer.m_impl;
    impl.view_options = std::move(p_options.view);
    if (glfwInit() == GLFW_FALSE)
    {
        return failure("Cannot start GLFW (no screen?)");
    }
    impl.glfw_ready = true;
#if defined(__EMSCRIPTEN__)
    // WebGL 2 (OpenGL ES 3), the GLES3 backend of Compages.
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#else
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 5);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_DEPTH_BITS, 24);
#endif
    impl.window = glfwCreateWindow(static_cast<int>(p_options.width),
                                   static_cast<int>(p_options.height),
                                   p_options.title.c_str(),
                                   nullptr,
                                   nullptr);
    if (impl.window == nullptr)
    {
        return failure("Cannot open an OpenGL 4.5 window");
    }
    glfwMakeContextCurrent(impl.window);
    glfwSetWindowUserPointer(impl.window, &impl);
    glfwSetScrollCallback(impl.window, &Impl::onScroll);
    glfwSwapInterval(1);
    // The web backend needs no loader: the pointer is not read there.
    if (auto ready = compages::gpu::init(
            reinterpret_cast<compages::gpu::LoadProc>(glfwGetProcAddress));
        !ready)
    {
        return failure(ready.error());
    }
    impl.started = true;
    return viewer;
}

// -----------------------------------------------------------------------------
ViewMaker Viewer::makeView()
{
    Impl* impl = m_impl.get();
    return [impl](compages::world::World& p_world)
    {
        auto view = std::make_unique<RenderedScene>(p_world, impl->view_options);
        impl->view = view.get();
        impl->failed = false;
        return std::unique_ptr<SceneView>(std::move(view));
    };
}

// -----------------------------------------------------------------------------
bool Viewer::draw(Seconds p_now)
{
    Impl& impl = *m_impl;
    glfwPollEvents();
    if (glfwWindowShouldClose(impl.window) == GLFW_TRUE)
    {
        return false;
    }
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(impl.window, &width, &height);
    if (width <= 0 || height <= 0)
    {
        // Minimised: nothing to draw into.
        return true;
    }
    compages::world::ViewFrame const frame = impl.readInput(width, height);
    bool drawn = true;
    {
        auto const& back = RenderedScene::BACKGROUND;
        compages::gpu::RenderPass pass(compages::gpu::PassDesc{
            .width = static_cast<std::uint32_t>(width),
            .height = static_cast<std::uint32_t>(height),
            .color = { back[0], back[1], back[2], 1.0F } });
        if (impl.view != nullptr)
        {
            impl.view->update(p_now, frame);
            if (Result<void> rendered = impl.view->render(); !rendered)
            {
                drawn = false;
                if (!impl.failed)
                {
                    std::cerr << "RobotIK viewer: " << rendered.error() << '\n';
                    impl.failed = true;
                }
            }
        }
    }
    glfwSwapBuffers(impl.window);
    return drawn;
}

// -----------------------------------------------------------------------------
bool Viewer::isOpen() const
{
    return m_impl && glfwWindowShouldClose(m_impl->window) == GLFW_FALSE;
}

// -----------------------------------------------------------------------------
RenderedScene* Viewer::getView() const
{
    return m_impl ? m_impl->view : nullptr;
}

// -----------------------------------------------------------------------------
void Viewer::setView(RenderedScene* p_view)
{
    m_impl->view = p_view;
    m_impl->failed = false;
}

} // namespace robotik
