// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// The C interface of the 3D view: robotik::Viewer, robotik::OffscreenGpu and
// robotik::RenderedScene behind opaque handles. As in robotik_c.cpp, every
// function that can fail runs in guarded(): no exception crosses.

#include "robotik_viewer_c.h"

#include "RobotIK/Viewer/Mosaic.hpp"
#include "RobotIK/Viewer/OffscreenGpu.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"
#include "RobotIK/Viewer/Viewer.hpp"

#include <cstring>
#include <exception>
#include <memory>
#include <optional>
#include <string>

// ****************************************************************************
//! A window or a context without a window, and the view drawn.
// ****************************************************************************
struct rkv_view
{
    //! The window, or empty for a view without a window.
    std::optional<robotik::Viewer> window;
    //! The context without a window, or empty for a window.
    std::optional<robotik::OffscreenGpu> offscreen;
    //! The tiles of a view without a window (a window has its own); freed
    //! before the context, which is declared before.
    std::unique_ptr<robotik::Mosaic> pictures;
    //! Makes the scene of the next tile, which only watches
    //! (@ref robotik::Mosaic::maker).
    robotik::ViewMaker watching;
    //! The same, whose scene gives their pictures to the robot cameras.
    robotik::ViewMaker seeing;
    //! Makes a scene that is not a tile and renders the robot cameras.
    robotik::ViewMaker eyes;

    // -----------------------------------------------------------------------------
    //! Keeps the two makers of the mosaic, once it exists.
    void makers()
    {
        watching = mosaic().maker(false);
        seeing = mosaic().maker(true);
        eyes = mosaic().eyes();
    }

    // -----------------------------------------------------------------------------
    //! @return The scenes of the objects opened with the maker.
    robotik::Mosaic& mosaic()
    {
        return window ? window->getMosaic() : *pictures;
    }
};

namespace
{

//! The reason of the last failure, per thread.
thread_local std::string g_error;

// ----------------------------------------------------------------------------
//! Runs @p p_body; an exception becomes @p p_failed and the message of
//! rkv_last_error.
// ----------------------------------------------------------------------------
template<class T, class F>
T guarded(T p_failed, F&& p_body) noexcept
{
    try
    {
        g_error.clear();
        return p_body();
    }
    catch (std::exception const& error)
    {
        g_error = error.what();
    }
    catch (...)
    {
        g_error = "unknown error";
    }
    return p_failed;
}

// ----------------------------------------------------------------------------
//! @return The view, or throws for NULL.
// ----------------------------------------------------------------------------
rkv_view& need(rkv_view* p_view)
{
    if (p_view == nullptr)
    {
        throw std::invalid_argument("NULL view");
    }
    return *p_view;
}

// ----------------------------------------------------------------------------
//! The function of rk_view_maker: makes a RenderedScene on the world of the
//! object being opened, which owns it, and draws it from now on. The scene
//! only watches: the robot cameras get no picture from it.
// ----------------------------------------------------------------------------
void* makeWatching(void* p_world, void* p_user)
{
    return guarded<void*>(nullptr, [&]() -> void* {
        rkv_view& view = need(static_cast<rkv_view*>(p_user));
        // The opened object takes it as a robotik::SceneView.
        return view.watching(*static_cast<compages::world::World*>(p_world)).release();
    });
}

// ----------------------------------------------------------------------------
//! The same, whose scene renders the pictures of the robot cameras.
// ----------------------------------------------------------------------------
void* makeSeeing(void* p_world, void* p_user)
{
    return guarded<void*>(nullptr, [&]() -> void* {
        rkv_view& view = need(static_cast<rkv_view*>(p_user));
        return view.seeing(*static_cast<compages::world::World*>(p_world)).release();
    });
}

// ----------------------------------------------------------------------------
//! A scene that is not a tile and renders the robot cameras.
// ----------------------------------------------------------------------------
void* makeEyes(void* p_world, void* p_user)
{
    return guarded<void*>(nullptr, [&]() -> void* {
        rkv_view& view = need(static_cast<rkv_view*>(p_user));
        return view.eyes(*static_cast<compages::world::World*>(p_world)).release();
    });
}

// ----------------------------------------------------------------------------
//! @return The grid of the arguments, or throws when one is not positive.
// ----------------------------------------------------------------------------
robotik::Mosaic::Grid gridOf(int p_columns, int p_rows)
{
    if (p_columns <= 0 || p_rows <= 0)
    {
        throw std::invalid_argument("a grid needs at least one column and one row");
    }
    return { static_cast<std::uint32_t>(p_columns), static_cast<std::uint32_t>(p_rows) };
}

} // namespace

// ----------------------------------------------------------------------------
RK_API char const* rkv_last_error(void)
{
    return g_error.c_str();
}

// ----------------------------------------------------------------------------
RK_API rkv_view* rkv_window_open(char const* p_title,
                                 int p_width,
                                 int p_height,
                                 int p_columns,
                                 int p_rows)
{
    return guarded<rkv_view*>(nullptr, [&]() -> rkv_view* {
        if (p_width <= 0 || p_height <= 0)
        {
            throw std::invalid_argument("the size of the window must be positive");
        }
        auto view = std::make_unique<rkv_view>();
        robotik::Viewer::Options options;
        options.title = p_title == nullptr ? "RobotIK" : p_title;
        options.width = static_cast<std::uint32_t>(p_width);
        options.height = static_cast<std::uint32_t>(p_height);
        options.view.cameras = false;
        options.grid = gridOf(p_columns, p_rows);
        // The caller keeps the pace (at most 60 pictures a second from
        // Python): a window that the desktop hides must not stop it.
        options.vsync = false;
        auto opened = robotik::Viewer::open(std::move(options));
        if (!opened)
        {
            throw std::runtime_error(opened.error());
        }
        view->window.emplace(opened.take());
        view->makers();
        return view.release();
    });
}

// ----------------------------------------------------------------------------
RK_API rkv_view* rkv_offscreen_open(int p_columns, int p_rows)
{
    return guarded<rkv_view*>(nullptr, [&]() -> rkv_view* {
        robotik::Mosaic::Grid const grid = gridOf(p_columns, p_rows);
        auto view = std::make_unique<rkv_view>();
        auto opened = robotik::OffscreenGpu::open();
        if (!opened)
        {
            throw std::runtime_error(opened.error());
        }
        view->offscreen.emplace(opened.take());
        robotik::RenderedScene::Options options;
        options.cameras = false;
        view->pictures = std::make_unique<robotik::Mosaic>(grid, options);
        view->makers();
        return view.release();
    });
}

// ----------------------------------------------------------------------------
RK_API void rkv_close(rkv_view* p_view)
{
    delete p_view;
}

// ----------------------------------------------------------------------------
RK_API rk_view_maker rkv_maker(rkv_view* p_view, int p_cameras)
{
    rk_view_maker maker{};
    if (p_view != nullptr)
    {
        maker.make = p_cameras != 0 ? &makeSeeing : &makeWatching;
        maker.user = p_view;
    }
    return maker;
}

// ----------------------------------------------------------------------------
RK_API rk_view_maker rkv_eyes(rkv_view* p_view)
{
    rk_view_maker maker{};
    if (p_view != nullptr)
    {
        maker.make = &makeEyes;
        maker.user = p_view;
    }
    return maker;
}

// ----------------------------------------------------------------------------
RK_API void rkv_detach(rkv_view* p_view)
{
    if (p_view == nullptr)
    {
        return;
    }
    p_view->mosaic().forget();
}

// ----------------------------------------------------------------------------
RK_API int rkv_draw(rkv_view* p_view, double p_now)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rkv_view& view = need(p_view);
        if (!view.window)
        {
            throw std::invalid_argument("this view has no window: take pictures instead");
        }
        if (!view.window->draw(robotik::Seconds(p_now)) && view.window->isOpen())
        {
            throw std::runtime_error("the GPU could not draw the view");
        }
        return static_cast<int>(RK_OK);
    });
}

// ----------------------------------------------------------------------------
RK_API int rkv_is_open(rkv_view* p_view)
{
    return p_view != nullptr && p_view->window && p_view->window->isOpen() ? 1 : 0;
}

// ----------------------------------------------------------------------------
RK_API int rkv_picture(rkv_view* p_view, double p_now, int p_width, int p_height, unsigned char* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rkv_view& view = need(p_view);
        robotik::Mosaic& mosaic = view.mosaic();
        bool shown = false;
        for (std::size_t i = 0; i < mosaic.countTiles(); ++i)
        {
            shown = shown || mosaic.getScene(i) != nullptr;
        }
        if (!shown)
        {
            throw std::logic_error("no view to take a picture of: open an object with the maker first");
        }
        if (p_width <= 0 || p_height <= 0 || p_out == nullptr)
        {
            throw std::invalid_argument("a picture needs a positive size and a buffer");
        }
        auto picture = mosaic.takePicture(robotik::Seconds(p_now),
                                               static_cast<std::uint32_t>(p_width),
                                               static_cast<std::uint32_t>(p_height));
        if (!picture)
        {
            throw std::runtime_error(picture.error());
        }
        std::span<std::uint8_t const> const bytes = picture.value().getBytes();
        std::memcpy(p_out, bytes.data(), std::size_t(p_width) * p_height * 3U);
        return static_cast<int>(RK_OK);
    });
}

// ----------------------------------------------------------------------------
RK_API int rkv_trail(rkv_view* p_view, char const* p_frame, int p_points)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rkv_view& view = need(p_view);
        if (p_points < 2)
        {
            throw std::invalid_argument("a path keeps 2 points or more");
        }
        view.mosaic().setTrail(p_frame == nullptr ? std::string() : std::string(p_frame),
                               static_cast<std::size_t>(p_points));
        return static_cast<int>(RK_OK);
    });
}

// ----------------------------------------------------------------------------
RK_API int rkv_mark(rkv_view* p_view, double const* p_pose)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rkv_view& view = need(p_view);
        if (p_pose == nullptr)
        {
            throw std::invalid_argument("no pose to mark");
        }
        robotik::Pose pose;
        pose.position = { p_pose[0], p_pose[1], p_pose[2] };
        pose.rotation = robotik::Quaternion(p_pose[3], p_pose[4], p_pose[5], p_pose[6]);
        view.mosaic().addMark(pose);
        return static_cast<int>(RK_OK);
    });
}

// ----------------------------------------------------------------------------
RK_API void rkv_clear_marks(rkv_view* p_view)
{
    if (p_view != nullptr)
    {
        p_view->mosaic().clearMarks();
    }
}
