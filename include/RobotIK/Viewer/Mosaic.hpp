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
//! world of its simulation and attached to its feed
//! (@ref robotik::Mosaic::attach). A
//! picture draws the scenes one after the other into their tile of the same
//! pass (the viewport of the camera of each view). The same mouse moves the
//! cameras of every tile: they keep the same point of view.
//!
//! @par Contract
//! - Promises: a step of a simulation draws nothing (the views only read
//!   memory then); the GPU works in @ref robotik::Mosaic::render and
//!   @ref robotik::Mosaic::takePicture. The simulations of the tiles may be
//!   stepped by other threads, as long as no step runs during a picture:
//!   each tile has its own scene, so the threads share nothing.
//! - Expects: @ref robotik::Mosaic::attach is called in the thread of the
//!   OpenGL context (the meshes go to the GPU when the scene draws them).
//!   The mosaic owns its scenes; a simulation that closes first leaves its
//!   tile empty (the scene detaches and is no longer drawn).
//! - Not real time: it draws on the host, not on the robot.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The scenes of a grid of tiles, drawn into one picture.
//!
//! @code
//! // Four copies of a scenario, side by side (tests/Viewer/TestMosaic.cpp).
//! // The cameras of the scenario are not drawn (perception: truth): the
//! // threads step without the GPU. A sensed scenario asks the owner of the
//! // pool to defer them (SceneFeed::setDeferred, then renderCameras).
//! robotik::Mosaic mosaic({ .columns = 2, .rows = 2 });
//! robotik::EnvironmentPool pool(4, [&](std::size_t) {
//!     return std::make_unique<robotik::SimulationEnvironment>(...); },
//!     robotik::Seed{ 1 }, 4);
//! for (std::size_t i = 0; i < 4; ++i)
//!     mosaic.attach(environment(i).simulation().cell().getFeed());
//! pool.reset();
//! pool.step();                        // 4 threads, no GPU
//! ROBOTIK_TRY_LET(picture, mosaic.takePicture(now, 640, 480));
//! @endcode
// ****************************************************************************
class Mosaic final: private compages::NotCopiable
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
    // -------------------------------------------------------------------------
    explicit Mosaic(Grid p_grid);

    // -------------------------------------------------------------------------
    //! Shows a simulation in the next free tile, in reading order: makes a
    //! scene on its world and attaches it to its feed. When the grid is
    //! full, or when every simulation shown has closed, the next call starts
    //! again at the first tile and forgets the others (a grid of one tile
    //! shows the last simulation attached). A forgotten scene that gives
    //! the camera pictures of a simulation still running stays, out of the
    //! grid, as eyes (@ref attachEyes): a tile that goes never makes a run
    //! blind.
    //! @param p_feed The feed of the simulation (@c RoboticCell::getFeed).
    //! @return The scene of the tile, owned by the mosaic.
    // -------------------------------------------------------------------------
    RenderedScene& attach(SceneFeed& p_feed);

    // -------------------------------------------------------------------------
    //! Attaches a scene that is not a tile and draws only what the robot
    //! cameras ask for (a sensed scenario): the copies of a pool that the
    //! grid does not show. Owned by the mosaic, in its OpenGL context; the
    //! eyes of the simulations that closed go at the next call.
    // -------------------------------------------------------------------------
    RenderedScene& attachEyes(SceneFeed& p_feed);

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
    //! Sets the speech bubble font for scenes created by subsequent calls
    //! to @ref attach and @ref attachEyes. Existing scenes keep their font.
    // -------------------------------------------------------------------------
    void setFont(std::filesystem::path p_font);

    // -------------------------------------------------------------------------
    //! Draws the path of a frame of each robot in every tile, now and in
    //! the tiles made later (@ref RenderedScene::setTrail).
    //! @param p_frame A link of the URDF (@c tool0); empty: no path.
    //! @param p_points The most points of a path.
    // -------------------------------------------------------------------------
    void setTrail(std::string p_frame,
                  std::size_t p_points = RenderedScene::DEFAULT_TRAIL_POINTS);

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
    //! Empties every tile: the tiles are free again. The scenes go, but the
    //! ones that give the camera pictures of a simulation still running,
    //! which stay as eyes until that simulation closes: the run does not
    //! change. Call it in the thread of the OpenGL context.
    // -------------------------------------------------------------------------
    void forget();

    Mosaic(Mosaic&&) = delete;
    Mosaic& operator=(Mosaic&&) = delete;

    //! @return The number of tiles.
    [[nodiscard]] std::size_t countTiles() const
    {
        return m_scenes.size();
    }
    //! @return The scene of tile @p_index (reading order), or null when the
    //!   tile is empty or out of the grid.
    [[nodiscard]] RenderedScene* getScene(std::size_t p_index) const
    {
        return p_index < m_scenes.size() ? m_scenes[p_index].get() : nullptr;
    }
    //! @return The grid, as built.
    [[nodiscard]] Grid getGrid() const
    {
        return m_grid;
    }

private:
    //! Takes a scene out of its tile: destroyed, or kept as eyes when it
    //! gives the camera pictures of a simulation still running.
    void retire(std::unique_ptr<RenderedScene>& p_scene);
    //! Puts the camera of each scene in its tile of a picture of
    //! @p_width x @p_height pixels.
    void place(std::uint32_t p_width, std::uint32_t p_height);

    //! The layout shared by the window and offscreen pictures.
    Grid m_grid;
    //! Speech bubble font for new tiles and camera views.
    std::filesystem::path m_font;
    //! New tiles inherit the path settings of the current tiles.
    RenderedScene::TrailSettings m_trail;
    //! The scene of each tile; null when empty.
    std::vector<std::unique_ptr<RenderedScene>> m_scenes;
    //! The scenes that only draw the camera pictures (@ref attachEyes).
    std::vector<std::unique_ptr<RenderedScene>> m_eyes;
    //! The tile the next scene goes to.
    std::size_t m_next = 0U;
    //! The picture of @ref takePicture, kept between calls.
    compages::renderer::RenderTarget m_picture;
    //! The poses of @ref addMark, given to the tiles made later.
    std::vector<Pose> m_marks;
};

} // namespace robotik
