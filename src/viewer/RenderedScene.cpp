// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Viewer/RenderedScene.hpp"
#include "Pictures.hpp"

#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginCatalog.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Scene/Components/Robots.hpp"

#include "Compages/Core/Transformation.hpp"
#include "Compages/GPU/Errors.hpp"
#include "Compages/Renderer/Animation/AnimationSystem.hpp"
#include "Compages/Renderer/Animation/Animator.hpp"
#include "Compages/Renderer/Assets/AssetManager.hpp"
#include "Compages/Renderer/Components/MeshRenderer.hpp"
#include "Compages/Renderer/Components/Text.hpp"
#include "Compages/Renderer/Import/UrdfLoader.hpp"
#include "Compages/World/Components/Camera.hpp"
#include "Compages/World/Controllers/Controls.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <mutex>
#include <numbers>
#include <set>
#include <span>
#include <stdexcept>
#include <vector>

namespace robotik
{

namespace
{
//! Tag of an entity whose shape or actor model this view drew. Not empty:
//! EnTT stores no value of an empty type, and World::set returns a reference to it.
struct Drawn
{
    bool drawn = true;
};

//! The worlds that have a view now: their lock.
struct ViewedWorlds
{
    std::mutex mutex;
    std::set<compages::world::World const*> worlds;
};
} // namespace

// -----------------------------------------------------------------------------
//! The worlds that have a view (one view per world at a time).
static ViewedWorlds& viewedWorlds()
{
    static ViewedWorlds viewed;
    return viewed;
}

// -----------------------------------------------------------------------------
//! Notes that @p_world has a view.
//! @return False when it already had one.
static bool claimWorld(compages::world::World const& p_world)
{
    ViewedWorlds& viewed = viewedWorlds();
    std::scoped_lock const lock(viewed.mutex);
    return viewed.worlds.insert(&p_world).second;
}

// -----------------------------------------------------------------------------
//! Notes that @p_world has no view any more.
static void unclaimWorld(compages::world::World const* p_world) noexcept
{
    if (p_world == nullptr)
    {
        return;
    }
    ViewedWorlds& viewed = viewedWorlds();
    std::scoped_lock const lock(viewed.mutex);
    viewed.worlds.erase(p_world);
}

// -----------------------------------------------------------------------------
//! The entity casts no shadow (a floor, a ground picture).
static void noShadow(compages::world::Entity p_entity)
{
    if (auto* mesh = p_entity.find<compages::renderer::MeshRenderer>())
    {
        mesh->flags =
            mesh->flags | compages::renderer::RenderFlags::NoShadowCaster;
    }
}

// -----------------------------------------------------------------------------
//! Side, in pixels, of the floor picture (@ref floorGrid).
static constexpr std::uint32_t FLOOR_PIXELS = 1500U;

// -----------------------------------------------------------------------------
//! A grey floor picture with a grid (a line every 10 cm on 3 m): its RGB8
//! pixels, top row first, made once.
static std::vector<std::uint8_t> const& floorGrid()
{
    static std::vector<std::uint8_t> const pixels = []()
    {
        // 3 m across: a line every 10 cm, a stronger one every 50 cm.
        constexpr int SIZE = static_cast<int>(FLOOR_PIXELS);
        constexpr int CELL = SIZE / 30;
        std::vector<std::uint8_t> rgb(static_cast<std::size_t>(SIZE) * SIZE *
                                      3U);
        for (int v = 0; v < SIZE; ++v)
        {
            for (int u = 0; u < SIZE; ++u)
            {
                auto line = [](int p_at, int p_every, int p_width)
                { return p_at % p_every < p_width; };
                bool const major = line(u, CELL * 5, 4) || line(v, CELL * 5, 4);
                bool const minor = line(u, CELL, 2) || line(v, CELL, 2);
                std::uint8_t const shade = major ? 58 : minor ? 70 : 82;
                std::size_t const i =
                    (static_cast<std::size_t>(v) * SIZE + u) * 3U;
                rgb[i] = shade;
                rgb[i + 1U] = static_cast<std::uint8_t>(shade + 2);
                rgb[i + 2U] = static_cast<std::uint8_t>(shade + 5);
            }
        }
        return rgb;
    }();
    return pixels;
}

// -----------------------------------------------------------------------------
//! Adds a picture to the assets of @p_scene from memory, as a picture file
//! would be loaded (sRGB, mipmaps, repeated). It stays on the CPU until the
//! first picture drawn: no file, and nothing on the GPU during a step.
//! @param p_rgb RGB8 pixels, top row first.
//! @return Its id; invalid when it cannot be added (said on the error output).
static compages::renderer::TextureAssetId
addPicture(compages::renderer::Scene& p_scene,
           std::string p_name,
           std::uint32_t p_width,
           std::uint32_t p_height,
           std::span<std::uint8_t const> p_rgb)
{
    compages::renderer::TextureAsset picture;
    picture.name = p_name;
    picture.description =
        compages::gpu::TextureDesc::image(
            p_width, p_height, compages::gpu::PixelFormat::SRGB8A8)
            .wrap(compages::gpu::Wrap::Repeat);
    picture.description.levels = 0U; // every mipmap, as a loaded file
    // RGBA, the bottom row first: the order of a picture file loaded by
    // Compages (it flips the rows for OpenGL).
    picture.pixels.resize(static_cast<std::size_t>(p_width) * p_height * 4U);
    for (std::uint32_t y = 0; y < p_height; ++y)
    {
        std::uint8_t const* from =
            p_rgb.data() +
            (static_cast<std::size_t>(p_height - 1U - y) * p_width * 3U);
        std::byte* to = picture.pixels.data() +
                        (static_cast<std::size_t>(y) * p_width * 4U);
        for (std::uint32_t x = 0; x < p_width; ++x)
        {
            to[4U * x] = std::byte{ from[3U * x] };
            to[4U * x + 1U] = std::byte{ from[3U * x + 1U] };
            to[4U * x + 2U] = std::byte{ from[3U * x + 2U] };
            to[4U * x + 3U] = std::byte{ 255U };
        }
    }
    auto added =
        p_scene.assets().addTexture(std::move(p_name), std::move(picture));
    if (!added)
    {
        std::cerr << "RobotIK view: " << added.error() << '\n';
        return {};
    }
    return added.value();
}

// -----------------------------------------------------------------------------
//! Depth-first search of an entity by name under @p_root.
static compages::world::Entity findNamed(compages::world::Entity p_root,
                                         std::string_view p_name)
{
    if (!p_root || p_root.name() == p_name)
    {
        return p_root;
    }
    compages::world::Entity found;
    p_root.children(
        [&found, p_name](compages::world::Entity p_child)
        {
            if (!found)
            {
                found = findNamed(p_child, p_name);
            }
        });
    return found;
}

// -----------------------------------------------------------------------------
//! The colour of the path of the robot @p_index: they differ when several
//! robots share a world.
static compages::Vector3f trailColor(std::size_t p_index)
{
    static constexpr std::array<std::array<float, 3>, 4> COLORS{ {
        { 0.20F, 0.85F, 0.95F }, // cyan
        { 0.98F, 0.62F, 0.18F }, // orange
        { 0.70F, 0.45F, 0.98F }, // violet
        { 0.45F, 0.92F, 0.40F }, // green
    } };
    std::array<float, 3> const& color = COLORS[p_index % COLORS.size()];
    return { color[0], color[1], color[2] };
}

// -----------------------------------------------------------------------------
RenderedScene::RenderedScene(compages::world::World& p_world)
{
    // The meshes of a view name the assets of its scene: a second view on
    // the same world would draw them with its own assets.
    if (!claimWorld(p_world))
    {
        raise<std::logic_error>("RenderedScene: the world already has a view");
    }
    m_world = &p_world;
    m_scene = std::make_unique<compages::renderer::Scene>(p_world);
    m_scene->background(BACKGROUND[0], BACKGROUND[1], BACKGROUND[2])
        .ambient(0.35F, 0.35F, 0.38F);
    // A sun about 40 degrees high, from the side: the shadows stretch on
    // the floor and show where each object stands.
    own(m_scene->sun("Sun"))
        .rotation(Radians(-0.75F), compages::Vector3f(1.0F, 0.0F, 0.6F));
    m_view_camera = own(m_scene->camera("ViewCamera"));
    m_scene->activeCamera(m_view_camera);
}

// -----------------------------------------------------------------------------
RenderedScene::~RenderedScene()
{
    detach();
    if (m_world != nullptr)
    {
        release();
        unclaimWorld(m_world);
    }
}

// -----------------------------------------------------------------------------
compages::world::Entity RenderedScene::own(compages::world::Entity p_entity)
{
    m_owned.push_back(p_entity.id());
    return p_entity;
}

// -----------------------------------------------------------------------------
void RenderedScene::release() noexcept
{
    compages::world::World& world = *m_world;
    for (compages::world::EntityId const id : m_owned)
    {
        world.destroy(id); // With its children; nothing if already gone.
    }
    for (compages::world::EntityId const id : m_marked)
    {
        world.remove<Drawn>(id);
        world.remove<compages::renderer::UrdfVisualsDrawn>(id);
    }
    m_owned.clear();
    m_marked.clear();
    m_actors.clear();
    m_floor = {};
    m_sheet = {};
    m_sheet_ready = false;
    m_grounded = false;
}

// -----------------------------------------------------------------------------
void RenderedScene::attach(SceneFeed& p_feed)
{
    if (m_world == nullptr)
    {
        raise<std::logic_error>(
            "RenderedScene::attach: the simulation of the view closed");
    }
    if (&p_feed.getWorld() != m_world)
    {
        raise<std::logic_error>(
            "RenderedScene::attach: the feed is not on the world of the view");
    }
    detach();
    m_closed = false;
    m_feed = &p_feed;
    start(p_feed.getFrame(), p_feed.getFraming());
    // The cameras that wait for pictures, and that no other view feeds.
    for (SceneFeed::FedCamera const& fed : p_feed.getCameras())
    {
        if (fed.camera->getSource() == nullptr)
        {
            fed.camera->setSource(makeFrameSource(*fed.camera, fed.link));
            m_fed.push_back(fed.camera);
        }
    }
    m_on_step = ScopedConnection<Seconds>(
        p_feed.stepped, [this](Seconds p_now) noexcept { record(p_now); });
    m_on_render = ScopedConnection<>(p_feed.rendering,
                                     [this]() noexcept { renderCameras(); });
    m_on_close =
        ScopedConnection<>(p_feed.closing, [this]() noexcept { close(); });
    // The world as it is now: the paths start here.
    record(p_feed.getTime());
}

// -----------------------------------------------------------------------------
void RenderedScene::detach()
{
    if (m_feed == nullptr)
    {
        return;
    }
    for (Camera* camera : m_fed)
    {
        camera->setSource(nullptr);
    }
    m_fed.clear();
    m_cameras.clear();
    m_on_step = {};
    m_on_render = {};
    // Still told when the simulation closes: what the view put in the world
    // is then gone with it, and the destructor must not touch the world.
    m_feed = nullptr;
    m_last_record.reset();
}

// -----------------------------------------------------------------------------
void RenderedScene::close() noexcept
{
    // Inside the emit of the feed: the connections are only cleared, which
    // the signal allows.
    detach();
    m_on_close = {};
    m_closed = true;
    m_actors.clear();
    m_trails.clear();
    // The world goes with the simulation: nothing to take back from it.
    unclaimWorld(m_world);
    m_world = nullptr;
}

// -----------------------------------------------------------------------------
void RenderedScene::start(compages::world::Entity p_world_frame,
                          ViewFraming const& p_framing)
{
    m_world_frame = p_world_frame;
    drawNew();
    applyChanges();
    findTrails();
    if (!m_grounded && !m_floor && p_framing.floor)
    {
        // A grid on the floor: distances and heights read at a glance.
        m_floor = own(m_scene->plane("Floor"));
        m_scene->look(m_floor.id(),
                      addPicture(*m_scene,
                                 "robotik_floor",
                                 FLOOR_PIXELS,
                                 FLOOR_PIXELS,
                                 floorGrid()));
        // In the world, not on the robot: a floating base would carry it.
        m_floor.parent(p_world_frame).position(0.0F, 0.0F, -0.001F).scale(3.0F);
        noShadow(m_floor);
    }
    auto metres = [](Vector3m const& p_point)
    {
        return compages::Vector3f(static_cast<float>(p_point.x.value()),
                                  static_cast<float>(p_point.y.value()),
                                  static_cast<float>(p_point.z.value()));
    };
    compages::Vector3f const eye = metres(p_framing.eye);
    m_view_camera.position(eye.x, eye.y, eye.z)
        .add<compages::world::Rig>(metres(p_framing.target));
    if (compages::world::Rig* rig =
            m_scene->world().routines().find<compages::world::Rig>(
                m_view_camera))
    {
        rig->controller.min_distance =
            static_cast<float>(p_framing.closest.value());
        rig->controller.max_distance =
            static_cast<float>(p_framing.farthest.value());
    }
    auto& lens = m_view_camera.get<compages::world::Camera>();
    if (p_framing.near_plane)
    {
        lens.near_plane = static_cast<float>(p_framing.near_plane->value());
    }
    if (p_framing.far_plane)
    {
        lens.far_plane = static_cast<float>(p_framing.far_plane->value());
    }
    if (p_framing.background)
    {
        // The Scene clears its view with its background.
        m_scene->background((*p_framing.background)[0],
                            (*p_framing.background)[1],
                            (*p_framing.background)[2]);
    }
}

// -----------------------------------------------------------------------------
Result<void> RenderedScene::upload()
{
    if (!m_uploaded)
    {
        ROBOTIK_TRY(m_scene->prepare());
        m_uploaded = true;
    }
    if (m_paint_dirty)
    {
        m_paint_dirty = false;
        ROBOTIK_TRY(m_paint.sync());
    }
    return {};
}

// -----------------------------------------------------------------------------
void RenderedScene::update(Seconds p_now, compages::world::ViewFrame p_frame)
{
    double const now = p_now.value();
    double const moved =
        m_last_update ? std::max(0.0, now - m_last_update->value()) : 0.0;
    m_last_update = p_now;
    p_frame.elapsed = compages::si::Seconds(moved);
    p_frame.total = compages::si::Seconds(now);
    if (m_closed)
    {
        return;
    }
    drawNew();
    applyChanges();
    m_scene->world().update(p_frame);
    // The clips and the skins of the people, with the time of the simulation.
    if (auto ticked = compages::renderer::AnimationSystem::tick(
            m_scene->world(), m_scene->assets(), p_frame.elapsed);
        !ticked)
    {
        std::cerr << "RobotIK view: " << ticked.error() << '\n';
    }
}

// -----------------------------------------------------------------------------
Result<void> RenderedScene::render(compages::renderer::RenderTarget& p_target)
{
    if (m_closed)
    {
        return failure("the simulation of this view is closed");
    }
    ROBOTIK_TRY(upload());
    drawHelps();
    m_scene->render(m_view_camera, p_target);
    if (compages::gpu::hasFrameError())
    {
        return failure(compages::gpu::takeFrameError());
    }
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RenderedScene::render()
{
    if (m_closed)
    {
        return failure("the simulation of this view is closed");
    }
    ROBOTIK_TRY(upload());
    drawHelps();
    m_scene->render(m_view_camera.id());
    if (compages::gpu::hasFrameError())
    {
        return failure(compages::gpu::takeFrameError());
    }
    return {};
}

// -----------------------------------------------------------------------------
Result<Image> RenderedScene::takePicture(Seconds p_now,
                                         std::uint32_t p_width,
                                         std::uint32_t p_height)
{
    ROBOTIK_TRY(m_picture.resize(p_width, p_height));
    compages::world::ViewFrame frame;
    frame.width = p_width;
    frame.height = p_height;
    update(p_now, frame);
    ROBOTIK_TRY(render(m_picture));
    ROBOTIK_TRY_LET(pixels, m_picture.readColor());
    // RGBA, the top row first, as RobotIK images: only the alpha goes.
    return pictureOf(pixels, p_width, p_height);
}

// -----------------------------------------------------------------------------
void RenderedScene::setFont(std::filesystem::path p_font)
{
    if (m_feed != nullptr || m_font_loaded)
    {
        raise<std::logic_error>(
            "RenderedScene::setFont: select the font before attach");
    }
    m_font = std::move(p_font);
}

// -----------------------------------------------------------------------------
void RenderedScene::setTrail(std::string p_frame, std::size_t p_points)
{
    m_trail = { std::move(p_frame), std::max<std::size_t>(p_points, 2U) };
    if (m_feed != nullptr)
    {
        findTrails();
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::findTrails()
{
    m_trails.clear();
    m_last_record.reset();
    if (m_trail.frame.empty())
    {
        return;
    }
    m_scene->world().each<ecs::RobotTag>(
        [this](compages::world::Entity p_root, ecs::RobotTag&)
        {
            compages::world::Entity const frame =
                findNamed(p_root, m_trail.frame);
            if (frame)
            {
                Trail trail{ frame, {} };
                trail.points.reserve(m_trail.max_points);
                m_trails.push_back(std::move(trail));
            }
        });
}

// -----------------------------------------------------------------------------
void RenderedScene::record(Seconds p_now) noexcept
{
    bool const reset = m_last_record && p_now < *m_last_record;
    m_last_record = p_now;
    if (reset)
    {
        // A picture of the run before is not for the new one.
        for (auto& camera : m_cameras)
        {
            camera->forget();
        }
    }
    if (m_feed != nullptr && !m_feed->isDeferred())
    {
        renderCameras(); // Draws the entities added since, first.
    }
    // The cell leaves the transforms of the world to their readers: the
    // paths read them after each step (no work when nothing moved).
    if (!m_trails.empty())
    {
        m_scene->world().update();
    }
    // 1 mm: a robot at rest adds no point, so the path keeps its history.
    constexpr float MOVED = 0.001F;
    for (Trail& trail : m_trails)
    {
        if (reset)
        {
            trail.points.clear();
        }
        compages::Vector3f const at = trail.frame.worldPosition();
        std::vector<compages::Vector3f>& points = trail.points;
        if (!points.empty() && (at - points.back()).norm() < MOVED)
        {
            continue;
        }
        if (points.size() == points.capacity())
        {
            // Full: drop the oldest quarter at once, not one point each step.
            points.erase(points.begin(),
                         points.begin() +
                             static_cast<std::ptrdiff_t>(points.size() / 4U));
        }
        points.push_back(at);
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::renderCameras() noexcept
{
    drawNew();
    applyChanges();
    // No step recorded yet: no world to give a time to.
    if (!m_last_record || m_cameras.empty())
    {
        return;
    }
    // The transforms of this step: the cell leaves them to their readers.
    m_scene->world().update();
    for (auto& camera : m_cameras)
    {
        camera->render(*m_last_record);
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::addMark(Pose const& p_pose)
{
    m_marks.push_back(p_pose);
}

// -----------------------------------------------------------------------------
void RenderedScene::clearMarks()
{
    m_marks.clear();
}

// -----------------------------------------------------------------------------
void RenderedScene::drawHelps()
{
    compages::renderer::DebugDraw& debug = m_scene->debug();
    for (std::size_t i = 0; i < m_trails.size(); ++i)
    {
        if (m_trails[i].points.size() >= 2U)
        {
            debug.polyline(m_trails[i].points, trailColor(i));
        }
    }
    if (m_marks.empty() || !m_world_frame)
    {
        return;
    }
    compages::Matrix44f const& world = m_world_frame.worldMatrix();
    for (Pose const& mark : m_marks)
    {
        compages::Vector3f const position(static_cast<float>(mark.position.x),
                                          static_cast<float>(mark.position.y),
                                          static_cast<float>(mark.position.z));
        compages::Quatf const rotation(static_cast<float>(mark.rotation.w),
                                       static_cast<float>(mark.rotation.x),
                                       static_cast<float>(mark.rotation.y),
                                       static_cast<float>(mark.rotation.z));
        debug.frame(compages::translate(world, position) * rotation.toMatrix(),
                    0.1F);
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::overlay(compages::world::Entity p_entity)
{
    compages::renderer::RenderFlags& flags =
        p_entity.get<compages::renderer::MeshRenderer>().flags;
    flags = flags | compages::renderer::RenderFlags::Helper;
}

// -----------------------------------------------------------------------------
void RenderedScene::drawNew() noexcept
{
    compages::world::World& world = m_scene->world();
    // Every entity that has a look is checked, not only the number of
    // entities: one may go and another come in the same step. A few tests
    // per entity; nothing is allocated when nothing is new.
    try
    {
        drawLinks();
        // Listed first: drawing adds entities, which an EnTT view must not
        // see change while it walks.
        std::vector<compages::world::EntityId> shapes;
        std::vector<compages::world::EntityId> actors;
        for (auto native : world.view<ecs::Shape>())
        {
            compages::world::EntityId const id(native);
            // A person with a model shows it, not the box that stands in.
            if (!world.has<Drawn>(id) && !world.has<ecs::ActorLook>(id))
            {
                shapes.push_back(id);
            }
        }
        for (auto native : world.view<ecs::ActorLook>())
        {
            compages::world::EntityId const id(native);
            if (!world.has<Drawn>(id))
            {
                actors.push_back(id);
            }
        }
        for (auto native : world.view<ecs::GroundPicture>())
        {
            compages::world::EntityId const id(native);
            if (!m_grounded && !world.has<Drawn>(id))
            {
                compages::world::Entity entity(world, id);
                entity.set(Drawn{});
                m_marked.push_back(id);
                drawGround(entity.get<ecs::GroundPicture>());
            }
        }
        for (compages::world::EntityId const id : shapes)
        {
            compages::world::Entity entity(world, id);
            entity.set(Drawn{});
            m_marked.push_back(id);
            drawShape(entity, entity.get<ecs::Shape>());
        }
        for (compages::world::EntityId const id : actors)
        {
            compages::world::Entity entity(world, id);
            entity.set(Drawn{});
            m_marked.push_back(id);
            drawActor(entity, entity.get<ecs::ActorLook>());
        }
    }
    catch (std::exception const& error)
    {
        std::cerr << "RobotIK view: " << error.what() << '\n';
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::drawLinks()
{
    compages::world::World& world = m_scene->world();
    // The links Compages will draw, and the children they have before: the
    // new children are the visuals, made by this view.
    std::vector<std::pair<compages::world::EntityId,
                          std::set<compages::world::EntityId>>>
        links;
    for (auto native : world.view<compages::world::UrdfVisuals>())
    {
        compages::world::EntityId const id(native);
        if (!world.has<compages::renderer::UrdfVisualsDrawn>(id))
        {
            std::set<compages::world::EntityId> children;
            compages::world::Entity(world, id).children(
                [&children](compages::world::Entity p_child)
                { children.insert(p_child.id()); });
            links.emplace_back(id, std::move(children));
        }
    }
    if (links.empty())
    {
        return;
    }
    if (auto drawn = compages::renderer::drawUrdfVisuals(*m_scene); !drawn)
    {
        std::cerr << "RobotIK view: " << drawn.error() << '\n';
    }
    for (auto const& [id, before] : links)
    {
        compages::world::Entity const link(world, id);
        if (!link.has<compages::renderer::UrdfVisualsDrawn>())
        {
            continue; // Not drawn: a mesh before it failed.
        }
        m_marked.push_back(id);
        link.children(
            [this, &before](compages::world::Entity p_child)
            {
                if (!before.contains(p_child.id()))
                {
                    m_owned.push_back(p_child.id());
                }
            });
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::drawShape(compages::world::Entity p_entity,
                              ecs::Shape const& p_object)
{
    auto const look = compages::renderer::color(
        p_object.color[0], p_object.color[1], p_object.color[2]);
    auto const x = static_cast<float>(p_object.size[0].value());
    auto const y = static_cast<float>(p_object.size[1].value());
    auto const z = static_cast<float>(p_object.size[2].value());
    // A decoration (a beam, a trail) is drawn for the eye only: the robot
    // cameras do not see it, as the range sensors do not.
    bool const decoration = p_entity.has<ecs::Decoration>();
    auto part = [&](char const* p_name,
                    float p_px,
                    float p_py,
                    float p_pz,
                    float p_sx,
                    float p_sy,
                    float p_sz)
    {
        compages::world::Entity mesh =
            own(m_scene->box(p_object.name + p_name, look))
                .parent(p_entity)
                .position(p_px, p_py, p_pz)
                .scale(p_sx, p_sy, p_sz);
        if (decoration)
        {
            overlay(mesh);
        }
    };
    if (p_object.type == ecs::Shape::Type::BOX)
    {
        part("_mesh", 0.0F, 0.0F, 0.0F, x, y, z);
        return;
    }
    // Open-top bin: same wall thickness (m) as scene::innerBounds /
    // CONTAINER_WALL. The parts do not overlap: two faces in the same plane
    // would flicker. North and south run the full length, east and west fit
    // between them, the floor fits inside the four walls.
    float const wall = static_cast<float>(ecs::CONTAINER_WALL.value());
    float const inner_x = std::max(x - 2.0F * wall, 0.0F);
    float const inner_y = std::max(y - 2.0F * wall, 0.0F);
    part("_floor", 0.0F, 0.0F, (wall - z) * 0.5F, inner_x, inner_y, wall);
    part("_north", 0.0F, (y - wall) * 0.5F, 0.0F, x, wall, z);
    part("_south", 0.0F, (wall - y) * 0.5F, 0.0F, x, wall, z);
    part("_east", (x - wall) * 0.5F, 0.0F, 0.0F, wall, inner_y, z);
    part("_west", (wall - x) * 0.5F, 0.0F, 0.0F, wall, inner_y, z);
}

// -----------------------------------------------------------------------------
FrameSource* RenderedScene::makeFrameSource(Camera& p_camera,
                                            compages::world::Entity p_link)
{
    m_cameras.push_back(
        std::make_unique<RenderedCamera>(*this, p_camera, p_link));
    return m_cameras.back().get();
}

// -----------------------------------------------------------------------------
void RenderedScene::drawGround(ecs::GroundPicture const& p_ground)
{
    Image const& p_image = p_ground.image;
    double const width = p_ground.width.value();
    double const height = p_ground.height.value();
    if (p_image.getFormat() != PixelFormat::RGB8 || p_image.isEmpty())
    {
        return;
    }
    // The plane lies in XY and faces +Z. Compages uses Y pointing up; robot
    // ground coordinates use Z pointing up.
    compages::world::Entity ground = own(m_scene->plane("Ground"));
    m_scene->look(ground.id(),
                  addPicture(*m_scene,
                             "robotik_ground",
                             p_image.getWidth(),
                             p_image.getHeight(),
                             { p_image.getData(), p_image.getBytes().size() }));
    ground
        .rotation(Radians(-0.5F * std::numbers::pi_v<float>),
                  compages::Vector3f(1.0F, 0.0F, 0.0F))
        .position(0.0F, 0.0F, 0.0F)
        .scale(static_cast<float>(width), static_cast<float>(height), 1.0F);
    noShadow(ground);
    m_grounded = true;
}

// -----------------------------------------------------------------------------
bool RenderedScene::openSheet(compages::world::Entity p_parent,
                              Length p_width,
                              Length p_height)
{
    double const width = p_width.value();
    double const height = p_height.value();
    if (!p_parent || width < 1e-4 || height < 1e-4)
    {
        return false;
    }
    if (!m_paint.create(512U, 512U))
    {
        return false;
    }
    if (!m_paint.bind(m_scene->assets(), "painter_canvas"))
    {
        return false;
    }
    // Unit plane faces +Z and lies in XY. This quaternion sends that +Z onto
    // the parent's +X (the painted normal) and the plane's +Y onto +Z.
    m_sheet =
        own(m_scene->plane("CanvasPaint"))
            .parent(p_parent)
            .position(0.012F, 0.0F, 0.0F)
            .rotation(compages::Quatf(0.5F, 0.5F, 0.5F, 0.5F))
            .scale(static_cast<float>(width), static_cast<float>(height), 1.0F);
    m_paint.applyLook(*m_scene, m_sheet.id());
    m_sheet_width = width;
    m_sheet_height = height;
    m_sheet_ready = true;
    return true;
}

// -----------------------------------------------------------------------------
void RenderedScene::applyChanges() noexcept
{
    compages::world::World& world = m_scene->world();
    try
    {
        // The people: the clip, the bubble, shown or hidden, when changed.
        for (auto& [id, actor] : m_actors)
        {
            compages::world::Entity entity(world, id);
            if (auto const* state = entity.find<ecs::ActorState>())
            {
                if (state->clip != actor.clip)
                {
                    actor.clip = state->clip;
                    animate(entity,
                            state->clip,
                            state->fade,
                            state->loop,
                            state->ground_speed);
                }
                if (state->shown != actor.shown)
                {
                    actor.shown = state->shown;
                    // No visibility switch in the renderer yet: a scale of
                    // zero hides it.
                    actor.model.scale(
                        actor.shown ? actor.scale
                                    : compages::Vector3f(0.0F, 0.0F, 0.0F));
                }
            }
            if (auto const* speech = entity.find<ecs::Speech>())
            {
                if (speech->text != actor.says)
                {
                    actor.says = speech->text;
                    say(entity, speech->text, speech->height);
                }
            }
        }
        // The sheet: one per view, the first the world has.
        if (!m_sheet_ready)
        {
            for (auto native : world.view<ecs::Canvas>())
            {
                compages::world::Entity entity(
                    world, compages::world::EntityId(native));
                ecs::Canvas const& canvas = entity.get<ecs::Canvas>();
                if (openSheet(entity, canvas.width, canvas.height))
                {
                    m_canvas = entity.id();
                    m_inked = 0;
                }
                break;
            }
        }
        if (m_sheet_ready)
        {
            auto const* canvas =
                compages::world::Entity(world, m_canvas).find<ecs::Canvas>();
            if (canvas != nullptr && canvas->dots.size() < m_inked)
            {
                m_inked = 0; // Opened again: emptied.
            }
            for (; canvas != nullptr && m_inked < canvas->dots.size();
                 ++m_inked)
            {
                ecs::Canvas::Dot const& dot = canvas->dots[m_inked];
                auto const color =
                    compages::renderer::CanvasTexture::Color::rgb(
                        static_cast<std::uint8_t>(dot.color[0] * 255.0F),
                        static_cast<std::uint8_t>(dot.color[1] * 255.0F),
                        static_cast<std::uint8_t>(dot.color[2] * 255.0F));
                // Mapping covers the unit plane (-0.5..0.5). Scale turns that
                // into metres.
                float const u = static_cast<float>(static_cast<double>(dot.y) /
                                                   m_sheet_width);
                float const v = static_cast<float>(static_cast<double>(dot.z) /
                                                   m_sheet_height);
                m_paint.paintLocal({ u, v, 0.0F }, color, 0.035F);
                // Sent to the GPU by the next upload, not during the step.
                m_paint_dirty = true;
            }
        }
    }
    catch (std::exception const& error)
    {
        std::cerr << "RobotIK view: " << error.what() << '\n';
    }
}

// -----------------------------------------------------------------------------
RenderedScene::ActorModel*
RenderedScene::findActor(compages::world::Entity p_entity)
{
    auto const found = m_actors.find(p_entity.id());
    return found == m_actors.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
void RenderedScene::drawActor(compages::world::Entity p_entity,
                              ecs::ActorLook const& p_look)
{
    auto loaded = m_scene->loadFile(p_look.model);
    if (!loaded)
    {
        std::cerr << "RobotIK view: " << loaded.error() << '\n';
        return;
    }
    ActorModel& actor = m_actors[p_entity.id()];
    actor.model = own(loaded.value());
    // glTF is Y up and faces +Z; an actor is Z up and faces +X. The turn of
    // 120 degrees about (1, 1, 1) sends glTF x, y, z to y, z, x.
    compages::Quatf const axes = compages::Quatf::fromAngleAxis(
        Radians(2.0 * std::numbers::pi / 3.0),
        compages::vector::normalize(compages::Vector3f(1.0F, 1.0F, 1.0F)));
    compages::Quatf const turn = compages::Quatf::fromAngleAxis(
        p_look.yaw, compages::Vector3f(0.0F, 0.0F, 1.0F));
    auto const scale = static_cast<float>(p_look.scale);
    actor.scale = compages::Vector3f(scale, scale, scale);
    actor.model.parent(p_entity)
        .position(0.0F, 0.0F, 0.0F)
        .rotation(turn * axes)
        .scale(scale);
    actor.bubble = own(m_scene->world().entity(p_entity.name() + "_says"));
    actor.bubble.parent(p_entity);
    if (!m_font_loaded && !m_font.empty())
    {
        m_scene->font(m_font);
        m_font_loaded = true;
    }
}

// -----------------------------------------------------------------------------
void RenderedScene::animate(compages::world::Entity p_entity,
                            std::string const& p_clip,
                            Seconds p_fade,
                            bool p_loop,
                            LinearVelocity p_ground_speed)
{
    double const ground_speed = p_ground_speed.value();
    ActorModel* actor = findActor(p_entity);
    if (actor == nullptr || p_clip.empty() || actor->missing.contains(p_clip))
    {
        return;
    }
    if (!m_scene->play(
            actor->model, p_clip, compages::si::Seconds(p_fade.value())))
    {
        actor->missing.insert(p_clip);
        std::cerr << "RobotIK: actor '" << p_entity.name() << "' has no clip '"
                  << p_clip << "'\n";
        return;
    }
    auto* animator = actor->model.find<compages::renderer::Animator>();
    if (animator == nullptr)
    {
        return;
    }
    animator->loop = p_loop;
    float speed = 1.0F;
    if (ground_speed > 0.0)
    {
        // The feet stay on the floor: the clip goes as fast as the body.
        auto stride = actor->strides.find(p_clip);
        if (stride == actor->strides.end())
        {
            double const measured =
                m_scene->groundSpeed(actor->model, p_clip).value();
            stride = actor->strides.emplace(p_clip, measured).first;
        }
        if (stride->second > 1e-3)
        {
            speed = static_cast<float>(ground_speed / stride->second);
        }
    }
    animator->speed = speed;
}

// -----------------------------------------------------------------------------
void RenderedScene::say(compages::world::Entity p_entity,
                        std::string const& p_text,
                        Length p_height)
{
    double const height = p_height.value();
    ActorModel* actor = findActor(p_entity);
    if (actor == nullptr || !m_font_loaded)
    {
        return;
    }
    if (p_text.empty())
    {
        actor->bubble.remove<compages::renderer::Tooltip>();
        return;
    }
    actor->bubble.position(0.0F, 0.0F, static_cast<float>(height));
    actor->bubble.set(
        compages::renderer::Tooltip{ .title = p_entity.name(),
                                     .text = p_text,
                                     .color = { 0.10F, 0.10F, 0.12F },
                                     .accent = { 0.15F, 0.35F, 0.75F },
                                     .background = { 0.97F, 0.97F, 0.94F },
                                     .opacity = 0.9F,
                                     .pixels = 14.0F });
}

} // namespace robotik
