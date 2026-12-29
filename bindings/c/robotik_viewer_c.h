// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// ****************************************************************************
//! @file robotik_viewer_c.h
//! The C interface of the 3D view of RobotIK (librobotik-viewer-c.so): a
//! window that shows a robot or a scenario, and pictures taken without a
//! screen, for the programs that use librobotik-c (Python with ctypes).
//!
//! Why a library apart from librobotik-c: only this one links OpenGL
//! (through librobotik-viewer). A training server loads librobotik-c alone
//! and carries no OpenGL; a program loads this one only when it wants to
//! see the robots.
//!
//! How: open a view (@ref rkv_window_open or @ref rkv_offscreen_open), give
//! its maker (@ref rkv_maker) to @c rk_robot_open, @c rk_simulation_open or
//! @c rk_pool_open, then draw (@ref rkv_draw) or take pictures
//! (@ref rkv_picture) between two steps. A view of a grid of tiles shows
//! several objects side by side, each one in its tile (C++:
//! robotik::Mosaic): the copies of a pool (@c p_shown of @c rk_pool_open).
//!
//! @par Contract
//! - Promises: no C++ exception leaves a function of this file. A function
//!   that fails returns @c RK_ERROR (or NULL) and keeps the reason for
//!   @ref rkv_last_error, in the calling thread.
//! - Expects: the view is opened before the object it draws, on the thread
//!   that steps that object (the OpenGL context is current there: Compages
//!   sends the meshes to the GPU when they load). The view owns what it
//!   draws: an object closed first leaves its tile empty, and the next
//!   object opened with its maker starts again at the first tile when no
//!   object shown is still open. @ref rkv_detach frees every tile at once.
//!   One view of either kind at a time in a program.
//! - Not real time; desktop only.
//!
//! @code
//! rkv_view* view = rkv_offscreen_open(1, 1);
//! rk_view_maker const maker = rkv_maker(view, 0);
//! rk_simulation* sim = rk_simulation_open(file, plugins, &maker);
//! rk_simulation_step(sim, 0.01, 100);
//! unsigned char rgb[320 * 240 * 3];
//! rkv_picture(view, rk_simulation_time(sim), 320, 240, rgb);
//! rk_simulation_close(sim);
//! rkv_close(view);
//! @endcode
// ****************************************************************************

#pragma once

#include "robotik_c.h"

#ifdef __cplusplus
extern "C" {
#endif

//! A window, or an OpenGL context without a window, and the views made by
//! its maker, one per tile (C++: robotik::Viewer or robotik::OffscreenGpu,
//! and robotik::Mosaic).
typedef struct rkv_view rkv_view;

//! @return Why the last failed call of this thread failed; empty text when
//!   none failed.
RK_API char const* rkv_last_error(void);

//! Opens a window with an OpenGL context, current on this thread.
//! @param p_title The title of the window.
//! @param p_width The width of the window, in screen pixels.
//! @param p_height The height of the window.
//! @param p_columns The tiles across: 1 for one object.
//! @param p_rows The tiles down: 1 for one object.
//! @return The view, or NULL (@ref rkv_last_error: no screen, no OpenGL
//!   4.5, a grid without a tile).
RK_API rkv_view* rkv_window_open(char const* p_title,
                                 int p_width,
                                 int p_height,
                                 int p_columns,
                                 int p_rows);

//! Opens an OpenGL context without a window (EGL), current on this thread,
//! for pictures on a computer without a screen.
//! @param p_columns, p_rows As for @ref rkv_window_open.
//! @return The view, or NULL (@ref rkv_last_error: no GPU, no EGL, a grid
//!   without a tile).
RK_API rkv_view* rkv_offscreen_open(int p_columns, int p_rows);

//! Closes the window or the context. Close the objects it draws first.
//! NULL is allowed.
RK_API void rkv_close(rkv_view* p_view);

//! @return The maker to give to an @c rk_*_open function. Each view it
//!   makes takes the next tile; when the grid is full, the next one starts
//!   again at the first tile (with one tile: each object opened replaces
//!   the last). A maker of a NULL view makes nothing (headless).
//! @param p_cameras Ignored, kept for the ABI. The scenario chooses
//!   whether its robot cameras see (@c perception.fidelity: @c sensed draws
//!   them in the context of this view, the object then steps on this
//!   thread; @c truth draws none): a run is the same with a window,
//!   without a screen, or without a view.
RK_API rk_view_maker rkv_maker(rkv_view* p_view, int p_cameras);

//! @return The maker of a scene that draws what the robot cameras ask for
//!   (a sensed scenario) in the context of this view, but is not a tile:
//!   give it to @c rk_pool_open (@c p_eyes) for the copies that the view
//!   does not show; the pool calls it only for a copy whose cameras wait for
//!   pictures, so a truth pool uses no GPU. A maker of a NULL view makes
//!   nothing.
RK_API rk_view_maker rkv_eyes(rkv_view* p_view);

//! Frees every tile of the view now, and the scenes that no running object
//! needs: a scene that draws the cameras of an object still open stays, out
//! of the grid, until that object closes, so its run does not change. Not
//! needed when the objects close: their scenes detach by themselves, and the
//! next object opened with the maker starts at the first tile.
RK_API void rkv_detach(rkv_view* p_view);

//! Draws the view in the window and shows it at once, without waiting for
//! the refresh of the screen: the caller keeps the pace (draw at most 60
//! times a second). A window that the desktop does not show (another
//! workspace, a locked screen) does not stop the caller.
//! @param p_now The clock of the object drawn (s): the clips of the people
//!   play for the time it moved.
//! @return @c RK_OK; @c RK_ERROR for a view without a window, or when the
//!   GPU failed.
RK_API int rkv_draw(rkv_view* p_view, double p_now);

//! @return 1 while the window is open; 0 once the user closed it, or for a
//!   view without a window.
RK_API int rkv_is_open(rkv_view* p_view);

//! Takes a picture of the view, from its camera: the whole grid, RGB, 3
//! bytes a pixel, top row first. Waits for the GPU.
//! @param p_now As for @ref rkv_draw.
//! @param p_out @p p_width * @p p_height * 3 bytes.
//! @return @c RK_OK, or @c RK_ERROR (no view made yet, a GPU error).
RK_API int rkv_picture(rkv_view* p_view,
                       double p_now,
                       int p_width,
                       int p_height,
                       unsigned char* p_out);

//! Draws the path that a frame of each robot follows (a tool), in every
//! tile, now and for the objects opened later. The robot cameras never see
//! it; the path starts again when the object is reset.
//! @param p_frame A link of the URDF (@c "tool0"); NULL or empty: no path.
//! @param p_points The most points of a path, 2 or more: the oldest go
//!   first; a point is kept when the frame moved by 1 mm.
//! @return @c RK_OK, or @c RK_ERROR (fewer than 2 points).
RK_API int rkv_trail(rkv_view* p_view, char const* p_frame, int p_points);

//! Draws the three axes of a pose (X red, Y green, Z blue) in every tile,
//! until @ref rkv_clear_marks: a point the program asks the robot to reach.
//! @param p_pose 7 values in the world (z up): x, y, z (m), then the
//!   rotation w, x, y, z, as @c rk_frame_pose writes them.
//! @return @c RK_OK, or @c RK_ERROR (NULL pose).
RK_API int rkv_mark(rkv_view* p_view, double const* p_pose);

//! Removes the axes of @ref rkv_mark.
RK_API void rkv_clear_marks(rkv_view* p_view);

#ifdef __cplusplus
}
#endif
