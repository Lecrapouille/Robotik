// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Mosaic.hpp
//! Shows several simulations side by side in one picture: the copies of a
//! scenario that a learning program steps together, one per tile of a grid.
//!
//! Why: a reinforcement learning program runs tens of copies of the same
//! scenario. One view shows one of them; a grid of 4 x 4 shows how the
//! candidates differ, in one window or one picture of a video.
//!
//! How: each tile is a @ref robotik::RenderedScene of its own, made on the
//! world of its simulation by the maker (@ref robotik::Mosaic::maker). A
//! picture draws the scenes one after the other into their tile of the same
//! pass (the viewport of the camera of each view). The same mouse moves the
//! cameras of every tile: they keep the same point of view.
//!
//! @par Contract
//! - Promises: a step of a simulation draws nothing (the hooks of the view
//!   only change memory); the GPU works in @ref robotik::Mosaic::render and
//!   @ref robotik::Mosaic::takePicture. The simulations of the tiles may be
//!   stepped by other threads, as long as no step runs during a picture:
//!   each tile has its own scene, so the threads share nothing.
//! - Expects: the simulations are opened in the thread of the OpenGL
//!   context (the meshes go to the GPU when the scene is made). They own
//!   their scene: call @ref robotik::Mosaic::forget before they close, or
//!   open new ones with the maker.
//! - Not real time: it draws on the host, not on the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The scenes of a grid of tiles, drawn into one picture.
//!
//! @code
//! // Four copies of a scenario, side by side (tests/Viewer/TestMosaic.cpp).
//! robotik::Mosaic mosaic({ .columns = 2, .rows = 2 }, { .cameras = false });
//! robotik::EnvironmentPool pool(4, [&](std::size_t) {
//!     return std::make_unique<robotik::SimulationEnvironment>(..., mosaic.maker()); },
//!     robotik::Seed{ 1 }, 4);
//! pool.reset();
//! pool.step();                        // 4 threads, no GPU
//! ROBOTIK_TRY_LET(picture, mosaic.takePicture(now, 640, 480));
//! @endcode
// ****************************************************************************
class Mosaic final
{
public:
    // *************************************************************************
    //! The number of tiles across and down.
    // *************************************************************************
    struct Grid
    {
        std::uint32_t columns = 1;
        std::uint32_t rows = 1;
    };

    //! The colour of the thin lines between the tiles: darker than the
    //! background of a scene, so that the tiles stand apart.
    static constexpr std::array<float, 3> GAP{ 0.04F, 0.05F, 0.07F };
    //! The width of these lines, in pixels.
    static constexpr std::uint32_t GAP_PIXELS = 2U;

    // -------------------------------------------------------------------------
    //! An empty grid; a grid of 0 column or 0 row has one.
    //! @param p_view What each view does (robot cameras, font).
    // -------------------------------------------------------------------------
    Mosaic(Grid p_grid, RenderedScene::Options p_view);

    // -------------------------------------------------------------------------
    //! The maker of the views, to give to each simulation when it opens.
    //! Each call makes the scene of the next free tile, in reading order.
    //! When the grid is full, the next call starts again at the first tile
    //! and forgets the others: the simulations that owned them must be
    //! closed (a grid of one tile shows the last simulation opened).
    // -------------------------------------------------------------------------
    [[nodiscard]] ViewMaker maker();

    // -------------------------------------------------------------------------
    //! The same maker, with the robot cameras of its views chosen here, not
    //! by the options of the grid: the simulation decides whether its
    //! cameras see, the grid only shows it.
    //! @param p_cameras True: the views give their pictures to the robot
    //!   cameras; false: they only watch.
    // -------------------------------------------------------------------------
    [[nodiscard]] ViewMaker maker(bool p_cameras);

    // -------------------------------------------------------------------------
    //! Makes a scene that renders the robot cameras and is not a tile: the
    //! copies of a pool that the grid does not show but whose robots see.
    //! The scene loads its meshes in the context of the mosaic; the object
    //! opened owns it.
    // -------------------------------------------------------------------------
    [[nodiscard]] ViewMaker eyes();

    // -------------------------------------------------------------------------
    //! Draws every tile into the render pass the host opened (a window),
    //! the empty ones in the colour of the gaps.
    //! @param p_now The time of the simulations: the clips of the people
    //!   play for the time it moved.
    //! @param p_frame The size of the pass and the input of the mouse,
    //!   given to the camera of every tile.
    //! @return The first error of the GPU, if any.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> render(Seconds p_now,
                                      compages::world::ViewFrame p_frame);

    // -------------------------------------------------------------------------
    //! A picture of the whole grid, without a window. Needs a current OpenGL
    //! context. It waits for the GPU: for a video, not for every step.
    //! @return The colours (RGB8, top row first), or the error of the GPU.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Image> takePicture(Seconds p_now,
                                            std::uint32_t p_width,
                                            std::uint32_t p_height);

    // -------------------------------------------------------------------------
    //! Draws the path of a frame of each robot in every tile, now and in
    //! the tiles made later (@ref RenderedScene::setTrail).
    //! @param p_frame A link of the URDF (@c tool0); empty: no path.
    //! @param p_points The most points of a path.
    // -------------------------------------------------------------------------
    void setTrail(std::string p_frame, std::size_t p_points);

    // -------------------------------------------------------------------------
    //! Draws the axes of @p_pose in every tile, now and in the tiles made
    //! later, until @ref clearMarks (@ref RenderedScene::addMark).
    //! @param p_pose In the frame of the world of the simulations (z up).
    // -------------------------------------------------------------------------
    void addMark(Pose const& p_pose);

    // -------------------------------------------------------------------------
    //! Removes the axes of @ref addMark from every tile.
    // -------------------------------------------------------------------------
    void clearMarks();

    // -------------------------------------------------------------------------
    //! Forgets every scene: call it before the simulations that own them
    //! close, when the window stays open. The tiles are free again.
    // -------------------------------------------------------------------------
    void forget();

    Mosaic(Mosaic const&) = delete;
    Mosaic& operator=(Mosaic const&) = delete;

    //! @return The number of tiles.
    [[nodiscard]] std::size_t countTiles() const
    {
        return m_scenes.size();
    }
    //! @return The scene of tile @p_index (reading order), or null when the
    //!   tile is empty or out of the grid.
    [[nodiscard]] RenderedScene* getScene(std::size_t p_index) const
    {
        return p_index < m_scenes.size() ? m_scenes[p_index] : nullptr;
    }
    //! @return The grid, as built.
    [[nodiscard]] Grid getGrid() const
    {
        return m_grid;
    }

private:
    //! Puts the camera of each scene in its tile of a picture of
    //! @p_width x @p_height pixels.
    void place(std::uint32_t p_width, std::uint32_t p_height);

    Grid m_grid;
    RenderedScene::Options m_view;
    //! The scene of each tile, owned by its simulation; null when empty.
    std::vector<RenderedScene*> m_scenes;
    //! The tile the next scene goes to.
    std::size_t m_next = 0U;
    //! The picture of @ref takePicture, kept between calls.
    compages::renderer::RenderTarget m_picture;
    //! The poses of @ref addMark, given to the tiles made later.
    std::vector<Pose> m_marks;
};

} // namespace robotik
