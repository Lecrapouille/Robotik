// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Viewer/Mosaic.hpp"
#include "Pictures.hpp"

#include "Compages/GPU/Errors.hpp"
#include "Compages/GPU/RenderPass.hpp"
#include "Compages/World/Components/Camera.hpp"

#include <algorithm>
#include <memory>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
void Mosaic::retire(std::unique_ptr<RenderedScene>& p_scene)
{
    // A scene that gives the pictures of a simulation still running leaves
    // the screen only: its cameras keep their pictures until it closes.
    if (p_scene != nullptr && p_scene->isAttached() && !p_scene->getCameras().empty())
    {
        m_eyes.push_back(std::move(p_scene));
    }
    p_scene.reset();
}

// -----------------------------------------------------------------------------
Mosaic::Mosaic(Grid p_grid)
    : m_grid{ std::max(1U, p_grid.columns), std::max(1U, p_grid.rows) },
      m_scenes(std::size_t(m_grid.columns) * m_grid.rows)
{
}

// -----------------------------------------------------------------------------
RenderedScene& Mosaic::attach(SceneFeed& p_feed)
{
    // A new round of simulations when the grid is full, or when every
    // simulation shown has closed (its scene detached itself): the old tiles
    // go, and the new round starts at the first tile.
    bool const alive = std::ranges::any_of(
        m_scenes, [](auto const& p_scene) { return p_scene && p_scene->isAttached(); });
    if (m_next >= m_scenes.size() || !alive)
    {
        std::erase_if(m_eyes, [](auto const& p_scene) { return !p_scene->isAttached(); });
        std::ranges::for_each(m_scenes, [this](auto& p_scene) { retire(p_scene); });
        m_next = 0U;
    }
    auto scene = std::make_unique<RenderedScene>(p_feed.getWorld());
    scene->setFont(m_font);
    scene->setTrail(m_trail.frame, m_trail.max_points);
    for (Pose const& mark : m_marks)
    {
        scene->addMark(mark);
    }
    scene->attach(p_feed);
    m_scenes[m_next] = std::move(scene);
    return *m_scenes[m_next++];
}

// -----------------------------------------------------------------------------
RenderedScene& Mosaic::attachEyes(SceneFeed& p_feed)
{
    // The eyes of the simulations that closed go.
    std::erase_if(m_eyes, [](auto const& p_scene) { return !p_scene->isAttached(); });
    auto& scene = m_eyes.emplace_back(std::make_unique<RenderedScene>(p_feed.getWorld()));
    scene->setFont(m_font);
    scene->attach(p_feed);
    return *scene;
}

// -----------------------------------------------------------------------------
void Mosaic::setFont(std::filesystem::path p_font)
{
    m_font = std::move(p_font);
}

// -----------------------------------------------------------------------------
void Mosaic::setTrail(std::string p_frame, std::size_t p_points)
{
    m_trail = { std::move(p_frame), p_points };
    for (auto const& scene : m_scenes)
    {
        if (scene != nullptr)
        {
            scene->setTrail(m_trail.frame, m_trail.max_points);
        }
    }
}

// -----------------------------------------------------------------------------
void Mosaic::addMark(Pose const& p_pose)
{
    m_marks.push_back(p_pose);
    for (auto const& scene : m_scenes)
    {
        if (scene != nullptr)
        {
            scene->addMark(p_pose);
        }
    }
}

// -----------------------------------------------------------------------------
void Mosaic::clearMarks()
{
    m_marks.clear();
    for (auto const& scene : m_scenes)
    {
        if (scene != nullptr)
        {
            scene->clearMarks();
        }
    }
}

// -----------------------------------------------------------------------------
void Mosaic::forget()
{
    std::erase_if(m_eyes, [](auto const& p_scene) { return !p_scene->isAttached(); });
    std::ranges::for_each(m_scenes, [this](auto& p_scene) { retire(p_scene); });
    m_next = 0U;
}

// -----------------------------------------------------------------------------
void Mosaic::place(std::uint32_t p_width, std::uint32_t p_height)
{
    // Half the gap on each inner side of a tile, none on the outer border.
    float const half_x = 0.5F * float(GAP_PIXELS) / float(std::max(1U, p_width));
    float const half_y = 0.5F * float(GAP_PIXELS) / float(std::max(1U, p_height));
    float const width = 1.0F / float(m_grid.columns);
    float const height = 1.0F / float(m_grid.rows);
    for (std::size_t i = 0; i < m_scenes.size(); ++i)
    {
        if (m_scenes[i] == nullptr || !m_scenes[i]->isAttached())
        {
            continue;
        }
        auto const column = std::uint32_t(i % m_grid.columns);
        // Reading order: the first row is at the top, the viewport counts
        // from the bottom.
        auto const row = m_grid.rows - 1U - std::uint32_t(i / m_grid.columns);
        float const left = (column == 0U) ? 0.0F : half_x;
        float const right = (column + 1U == m_grid.columns) ? 0.0F : half_x;
        float const bottom = (row == 0U) ? 0.0F : half_y;
        float const top = (row + 1U == m_grid.rows) ? 0.0F : half_y;
        m_scenes[i]->getViewCamera().get<compages::world::Camera>().viewport = {
            .x = float(column) * width + left,
            .y = float(row) * height + bottom,
            .width = width - left - right,
            .height = height - bottom - top
        };
    }
}

// -----------------------------------------------------------------------------
Result<void> Mosaic::render(Seconds p_now, compages::world::ViewFrame p_frame)
{
    place(p_frame.width, p_frame.height);
    for (auto const& scene : m_scenes)
    {
        // An empty tile, or a simulation that closed.
        if (scene == nullptr || !scene->isAttached())
        {
            continue;
        }
        scene->update(p_now, p_frame);
        ROBOTIK_TRY(scene->render());
    }
    return {};
}

// -----------------------------------------------------------------------------
Result<Image> Mosaic::takePicture(Seconds p_now,
                                  std::uint32_t p_width,
                                  std::uint32_t p_height)
{
    if (auto sized = m_picture.resize(p_width, p_height); !sized)
    {
        return failure(sized.error());
    }
    compages::world::ViewFrame frame;
    frame.width = p_width;
    frame.height = p_height;
    {
        compages::gpu::RenderPass pass(
            m_picture.framebuffer(),
            { .color = { GAP[0], GAP[1], GAP[2], 1.0F } });
        ROBOTIK_TRY(render(p_now, frame));
    }
    if (compages::gpu::hasFrameError())
    {
        return failure(compages::gpu::takeFrameError());
    }
    auto pixels = m_picture.readColor();
    if (!pixels)
    {
        return failure(pixels.error());
    }
    return pictureOf(pixels.value(), p_width, p_height);
}

} // namespace robotik
