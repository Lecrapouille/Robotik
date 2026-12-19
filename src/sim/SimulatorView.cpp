// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "SimulatorView.hpp"

#include "SimulatorDisplay.hpp"

#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Robot/Sensors/Image.hpp"

#include "Compages/GPU/RenderPass.hpp"
#include "Compages/Renderer/Procedural/CanvasTexture.hpp"
#include "Compages/Renderer/Components/MeshRenderer.hpp"
#include "Compages/World/Components/Camera.hpp"
#include "Compages/Renderer/Animation/Animator.hpp"
#include "Compages/Renderer/Components/Text.hpp"

#include <algorithm>
#include <vector>

#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <numbers>
#include <stdexcept>

// -----------------------------------------------------------------------------
bool ShownPicture::resize(std::uint32_t p_width, std::uint32_t p_height)
{
    if (p_width == width && p_height == height)
    {
        return width != 0;
    }
    width = 0;
    height = 0;
    auto made = compages::gpu::Texture::create(
        { .format = compages::gpu::PixelFormat::RGB8, .width = p_width, .height = p_height });
    if (!made)
    {
        std::cerr << "Camera picture: " << made.error() << '\n';
        return false;
    }
    color = std::move(made.value());
    width = p_width;
    height = p_height;
    return true;
}

// -----------------------------------------------------------------------------
RenderedCamera::RenderedCamera(
    compages::renderer::Scene& p_scene,
    robotik::Camera const& p_camera,
    compages::world::Entity p_link)
    : m_scene(p_scene)
{
    compages::world::Entity const active = p_scene.activeCamera();

    m_entity = p_scene.camera(p_camera.getName()).parent(p_link);
    sync(p_camera);
    auto& lens = m_entity.get<compages::world::Camera>();
    lens.fov =
        units::angle::radian_t(p_camera.getIntrinsics().getFov().value());
    lens.near_plane = 0.03F;
    lens.far_plane = 20.0F;
    // The robot does not see the helps drawn for the operator.
    lens.sees_helpers = false;
    if (active)
    {
        p_scene.activeCamera(active);
    }
}

// -----------------------------------------------------------------------------
bool RenderedCamera::capture(robotik::Camera const& p_camera,
                             robotik::CameraFrame& p_frame) noexcept
{
    robotik::CameraIntrinsics const& intrinsics = p_camera.getIntrinsics();
    if (auto sized = m_target.resize(intrinsics.width, intrinsics.height); !sized)
    {
        std::cerr << "Robot camera: " << sized.error() << '\n';
        return false;
    }
    sync(p_camera);
    m_scene.render(m_entity, m_target);
    // RGBA, the top row first, as RobotIK images: only the alpha goes.
    auto pixels = m_target.readColor();
    if (!pixels)
    {
        return false;
    }
    std::vector<std::byte> const& bytes = pixels.value();
    p_frame.rgb.resize(
        intrinsics.width, intrinsics.height, robotik::PixelFormat::RGB8);
    if (bytes.size() < std::size_t(intrinsics.width) * intrinsics.height * 4U)
    {
        return false;
    }
    for (std::uint32_t y = 0; y < intrinsics.height; ++y)
    {
        auto* row = p_frame.rgb.getRow<std::uint8_t>(y);
        std::byte const* from = bytes.data() + std::size_t(y) * intrinsics.width * 4U;
        for (std::uint32_t x = 0; x < intrinsics.width; ++x)
        {
            row[3U * x] = std::to_integer<std::uint8_t>(from[4U * x]);
            row[3U * x + 1U] = std::to_integer<std::uint8_t>(from[4U * x + 1U]);
            row[3U * x + 2U] = std::to_integer<std::uint8_t>(from[4U * x + 2U]);
        }
    }
    // An RGB-D camera: the distance along the optical axis, in metres
    // (+infinity where nothing was drawn).
    if (p_camera.getConfig().depth)
    {
        auto metres = m_target.readDepth(m_entity.get<compages::world::Camera>());
        if (!metres)
        {
            return false;
        }
        p_frame.depth.resize(intrinsics.width, intrinsics.height, robotik::PixelFormat::Depth32F);
        for (std::uint32_t y = 0; y < intrinsics.height; ++y)
        {
            std::memcpy(p_frame.depth.getRow<float>(y),
                        metres.value().data() +
                            std::size_t(y) * intrinsics.width,
                        std::size_t(intrinsics.width) * sizeof(float));
        }
    }
    else
    {
        p_frame.depth = robotik::Image{};
    }
    return true;
}

// -----------------------------------------------------------------------------
void RenderedCamera::sync(robotik::Camera const& p_camera)
{
    // Compages cameras look down their -Z, optical frames down their +Z.
    robotik::Pose const& mount = p_camera.getConfig().mount;
    robotik::Quaternion const rotation =
        (mount.rotation *
         robotik::Quaternion::fromAngleAxis(robotik::Radians(std::numbers::pi), { 1.0, 0.0, 0.0 }))
            .normalized();
    m_entity
        .position(static_cast<float>(mount.position.x),
                  static_cast<float>(mount.position.y),
                  static_cast<float>(mount.position.z))
        .rotation(compages::Quatf(static_cast<float>(rotation.w),
                                        static_cast<float>(rotation.x),
                                        static_cast<float>(rotation.y),
                                        static_cast<float>(rotation.z)));
}

// -----------------------------------------------------------------------------
compages::world::Entity
SimulatorView::loadModel(compages::world::World& /*p_world*/,
                         std::filesystem::path const& p_urdf)
{
    auto loaded = m_scene.loadFile(p_urdf);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    return loaded.value();
}

// -----------------------------------------------------------------------------
compages::world::Entity
SimulatorView::loadRobot(compages::world::World& /*p_world*/,
                         std::filesystem::path const& p_urdf)
{
    auto loaded = m_scene.loadFile(p_urdf);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    return loaded.value();
}

// -----------------------------------------------------------------------------
void SimulatorView::drawObject(compages::world::Entity p_entity,
                               robotik::ecs::Shape const& p_object)
{
    auto const look = compages::renderer::color(
        p_object.color[0], p_object.color[1], p_object.color[2]);
    auto const x = static_cast<float>(p_object.size[0].value());
    auto const y = static_cast<float>(p_object.size[1].value());
    auto const z = static_cast<float>(p_object.size[2].value());
    // A decoration (a beam, a trail) is drawn for the eye only: the robot
    // cameras do not see it, as the range sensors do not.
    bool const decoration = p_entity.has<robotik::ecs::Decoration>();
    auto part = [&](char const* p_name,
                    float p_px,
                    float p_py,
                    float p_pz,
                    float p_sx,
                    float p_sy,
                    float p_sz)
    {
        compages::world::Entity mesh = m_scene.box(p_object.name + p_name, look)
                                           .parent(p_entity)
                                           .position(p_px, p_py, p_pz)
                                           .scale(p_sx, p_sy, p_sz);
        if (decoration)
        {
            overlay(mesh);
        }
    };
    if (p_object.type == robotik::ecs::Shape::Type::BOX)
    {
        part("_mesh", 0.0F, 0.0F, 0.0F, x, y, z);
        return;
    }
    // Open-top bin: same wall thickness (m) as scene::innerBounds /
    // CONTAINER_WALL. The parts do not overlap: two faces in the same plane
    // would flicker. North and south run the full length, east and west fit
    // between them, the floor fits inside the four walls.
    float const wall = static_cast<float>(robotik::ecs::CONTAINER_WALL.value());
    float const inner_x = std::max(x - 2.0F * wall, 0.0F);
    float const inner_y = std::max(y - 2.0F * wall, 0.0F);
    part("_floor", 0.0F, 0.0F, (wall - z) * 0.5F, inner_x, inner_y, wall);
    part("_north", 0.0F, (y - wall) * 0.5F, 0.0F, x, wall, z);
    part("_south", 0.0F, (wall - y) * 0.5F, 0.0F, x, wall, z);
    part("_east", (x - wall) * 0.5F, 0.0F, 0.0F, wall, inner_y, z);
    part("_west", (wall - x) * 0.5F, 0.0F, 0.0F, wall, inner_y, z);
}

// -----------------------------------------------------------------------------
void noShadow(compages::world::Entity p_entity)
{
    if (auto* mesh = p_entity.find<compages::renderer::MeshRenderer>())
    {
        mesh->flags =
            mesh->flags | compages::renderer::RenderFlags::NoShadowCaster;
    }
}

// -----------------------------------------------------------------------------
std::filesystem::path floorGrid()
{
    // 3 m across: a line every 10 cm, a stronger one every 50 cm.
    constexpr int SIZE = 1500;
    constexpr int CELL = SIZE / 30;
    std::filesystem::path const path =
        std::filesystem::temp_directory_path() / "robotik_floor.ppm";
    std::ofstream file(path, std::ios::binary);
    file << "P6\n" << SIZE << ' ' << SIZE << "\n255\n";
    std::vector<unsigned char> row(static_cast<std::size_t>(SIZE) * 3U);
    for (int v = 0; v < SIZE; ++v)
    {
        for (int u = 0; u < SIZE; ++u)
        {
            auto line = [](int p_at, int p_every, int p_width)
            { return p_at % p_every < p_width; };
            bool const major = line(u, CELL * 5, 4) || line(v, CELL * 5, 4);
            bool const minor = line(u, CELL, 2) || line(v, CELL, 2);
            unsigned char const shade = major ? 58 : minor ? 70 : 82;
            std::size_t const i = static_cast<std::size_t>(u) * 3U;
            row[i] = shade;
            row[i + 1U] = static_cast<unsigned char>(shade + 2);
            row[i + 2U] = static_cast<unsigned char>(shade + 5);
        }
        file.write(reinterpret_cast<char const*>(row.data()),
                   static_cast<std::streamsize>(row.size()));
    }
    return path;
}

// -----------------------------------------------------------------------------
robotik::FrameSource*
SimulatorView::makeFrameSource(robotik::Camera& p_camera,
                               compages::world::Entity p_link)
{
    m_cameras.push_back(std::make_unique<RenderedCamera>(
        m_scene, p_camera, p_link));
    return m_cameras.back().get();
}

// -----------------------------------------------------------------------------
void SimulatorView::paintGround(robotik::Image const& p_image,
                                robotik::Length p_width,
                                robotik::Length p_height)
{
    double const width = p_width.value();
    double const height = p_height.value();
    if (p_image.getFormat() != robotik::PixelFormat::RGB8 || p_image.isEmpty())
    {
        return;
    }
    m_ground_file =
        std::filesystem::temp_directory_path() / "robotik_ground.ppm";
    std::ofstream file(m_ground_file, std::ios::binary);
    file << "P6\n"
         << p_image.getWidth() << ' ' << p_image.getHeight() << "\n255\n";
    file.write(reinterpret_cast<char const*>(p_image.getData()),
               static_cast<std::streamsize>(p_image.getBytes().size()));
    if (!file)
    {
        return;
    }
    file.close();
    // The plane lies in XY and faces +Z. Compages uses Y pointing up; robot
    // ground coordinates use Z pointing up.
    compages::world::Entity ground = m_scene.plane(
        "Ground", compages::renderer::texture(m_ground_file.string()));
    ground
        .rotation(robotik::Radians(-0.5F * std::numbers::pi_v<float>),
                  compages::Vector3f(1.0F, 0.0F, 0.0F))
        .position(0.0F, 0.0F, 0.0F)
        .scale(static_cast<float>(width), static_cast<float>(height), 1.0F);
    noShadow(ground);
    m_grounded = true;
}

// -----------------------------------------------------------------------------
bool SimulatorView::openCanvas(compages::world::Entity p_parent,
                               robotik::Length p_width,
                               robotik::Length p_height)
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
    if (!m_paint.bind(m_scene.assets(), "painter_canvas"))
    {
        return false;
    }
    // Unit plane faces +Z and lies in XY. This quaternion sends that +Z onto
    // the parent's +X (the painted normal) and the plane's +Y onto +Z.
    m_sheet =
        m_scene.plane("CanvasPaint")
            .parent(p_parent)
            .position(0.012F, 0.0F, 0.0F)
            .rotation(compages::Quatf(0.5F, 0.5F, 0.5F, 0.5F))
            .scale(static_cast<float>(width), static_cast<float>(height), 1.0F);
    m_paint.applyLook(m_scene, m_sheet.id());
    m_sheet_width = width;
    m_sheet_height = height;
    m_sheet_ready = true;
    return true;
}

// -----------------------------------------------------------------------------
void SimulatorView::ink(robotik::Length p_y,
                        robotik::Length p_z,
                        float p_red,
                        float p_green,
                        float p_blue)
{
    double const y = p_y.value();
    double const z = p_z.value();
    if (!m_sheet_ready)
    {
        return;
    }
    auto const color = compages::renderer::CanvasTexture::Color::rgb(
        static_cast<std::uint8_t>(p_red * 255.0F),
        static_cast<std::uint8_t>(p_green * 255.0F),
        static_cast<std::uint8_t>(p_blue * 255.0F));
    // Mapping covers the unit plane (-0.5..0.5). Scale turns that into metres.
    float const u = static_cast<float>(y / m_sheet_width);
    float const v = static_cast<float>(z / m_sheet_height);
    m_paint.paintLocal({ u, v, 0.0F }, color, 0.035F);
    (void)m_paint.sync();
}

// -----------------------------------------------------------------------------
ShownPicture const& SimulatorView::frameTarget(std::size_t p_index)
{
    while (m_frames.size() <= p_index)
    {
        m_frames.push_back(std::make_unique<ShownPicture>());
    }
    return *m_frames[p_index];
}

//! Depth shown as grey: this near (m) is white...
static constexpr float DEPTH_NEAR_M = 0.3F;
//! ... and this far is nearly black; beyond, and no depth, black.
static constexpr float DEPTH_FAR_M = 10.0F;

// -----------------------------------------------------------------------------
bool SimulatorView::showFrame(std::size_t p_index,
                              robotik::CameraFrame const& p_frame,
                              bool p_depth)
{
    robotik::Image const& image = p_frame.rgb;
    if (image.getFormat() != robotik::PixelFormat::RGB8 || image.isEmpty())
    {
        return false;
    }
    robotik::Image const& depth = p_frame.depth;
    bool const show_depth = p_depth && !depth.isEmpty() &&
                            depth.getFormat() == robotik::PixelFormat::Depth32F;
    (void)frameTarget(p_index);
    ShownPicture& target = *m_frames[p_index];
    std::uint32_t const width = image.getWidth();
    std::uint32_t const height = image.getHeight();
    bool const same_size = target.width == width && target.height == height;
    if (same_size && target.sequence == p_frame.sequence && target.depth == show_depth)
    {
        return true;
    }
    if (!target.resize(width, height))
    {
        return false;
    }
    // The texture wants the bottom row first.
    std::size_t const stride = std::size_t(width) * 3U;
    m_pixels.resize(stride * height);
    for (std::uint32_t y = 0; y < height; ++y)
    {
        std::byte* out = m_pixels.data() + (height - 1U - y) * stride;
        if (!show_depth)
        {
            std::memcpy(out, image.getRow<std::uint8_t>(y), stride);
            continue;
        }
        float const* metres =
            depth.getRow<float>(y * depth.getHeight() / height);
        for (std::uint32_t x = 0; x < width; ++x)
        {
            float const d = metres[x * depth.getWidth() / width];
            float const t = std::isfinite(d) && d > 0.0F
                                ? 1.0F - std::clamp((d - DEPTH_NEAR_M) / (DEPTH_FAR_M - DEPTH_NEAR_M),
                                                    0.0F, 1.0F)
                                : 0.0F;
            auto const grey = static_cast<std::byte>(std::lround(255.0F * t));
            out[3U * x] = grey;
            out[3U * x + 1U] = grey;
            out[3U * x + 2U] = grey;
        }
    }
    if (!target.color.write(m_pixels))
    {
        return false;
    }
    target.sequence = p_frame.sequence;
    target.depth = show_depth;
    return true;
}

// --- Actors -----------------------------------------------------------------

// -----------------------------------------------------------------------------
SimulatorView::ActorModel* SimulatorView::actorModel(compages::world::Entity p_entity)
{
    auto const found = m_actors.find(p_entity.id());
    return found == m_actors.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
void SimulatorView::drawActor(compages::world::Entity p_entity,
                              std::filesystem::path const& p_model,
                              robotik::Radians p_yaw,
                              double p_scale)
{
    auto loaded = m_scene.loadFile(p_model);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    ActorModel& actor = m_actors[p_entity.id()];
    actor.model = loaded.value();
    // glTF is Y up and faces +Z; an actor is Z up and faces +X. The turn of
    // 120 degrees about (1, 1, 1) sends glTF x, y, z to y, z, x.
    compages::Quatf const axes = compages::Quatf::fromAngleAxis(
        robotik::Radians(2.0 * std::numbers::pi / 3.0),
        compages::vector::normalize(compages::Vector3f(1.0F, 1.0F, 1.0F)));
    compages::Quatf const turn = compages::Quatf::fromAngleAxis(
        p_yaw, compages::Vector3f(0.0F, 0.0F, 1.0F));
    auto const scale = static_cast<float>(p_scale);
    actor.scale = compages::Vector3f(scale, scale, scale);
    actor.model.parent(p_entity).position(0.0F, 0.0F, 0.0F).rotation(turn * axes).scale(scale);
    actor.bubble = m_scene.world().entity(p_entity.name() + "_says");
    actor.bubble.parent(p_entity);
    if (!m_font)
    {
#ifdef ROBOTIK_FONTS_DIR
        m_scene.font(std::filesystem::path(ROBOTIK_FONTS_DIR) / "Roboto-Medium.ttf");
        m_font = true;
#endif
    }
}

// -----------------------------------------------------------------------------
void SimulatorView::animate(compages::world::Entity p_entity,
                            std::string const& p_clip,
                            robotik::Seconds p_fade,
                            bool p_loop,
                            robotik::LinearVelocity p_ground_speed)
{
    double const ground_speed = p_ground_speed.value();
    ActorModel* actor = actorModel(p_entity);
    if (actor == nullptr || p_clip.empty() || actor->missing.contains(p_clip))
    {
        return;
    }
    if (!m_scene.play(actor->model, p_clip, compages::si::Seconds(p_fade.value())))
    {
        actor->missing.insert(p_clip);
        std::cerr << "RobotIK: actor '" << p_entity.name() << "' has no clip '" << p_clip
                  << "'\n";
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
            double const measured = m_scene.groundSpeed(actor->model, p_clip).value();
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
void SimulatorView::say(compages::world::Entity p_entity,
                        std::string const& p_text,
                        robotik::Length p_height)
{
    double const height = p_height.value();
    ActorModel* actor = actorModel(p_entity);
    if (actor == nullptr || !m_font)
    {
        return;
    }
    if (p_text.empty())
    {
        actor->bubble.remove<compages::renderer::Tooltip>();
        return;
    }
    actor->bubble.position(0.0F, 0.0F, static_cast<float>(height));
    actor->bubble.set(compages::renderer::Tooltip{ .title = p_entity.name(),
                                                   .text = p_text,
                                                   .color = { 0.10F, 0.10F, 0.12F },
                                                   .accent = { 0.15F, 0.35F, 0.75F },
                                                   .background = { 0.97F, 0.97F, 0.94F },
                                                   .opacity = 0.9F,
                                                   .pixels = 14.0F });
}

// -----------------------------------------------------------------------------
void SimulatorView::setShown(compages::world::Entity p_entity, bool p_shown)
{
    ActorModel* actor = actorModel(p_entity);
    if (actor == nullptr)
    {
        return;
    }
    // No visibility switch in the renderer yet: a scale of zero hides it.
    actor->model.scale(p_shown ? actor->scale : compages::Vector3f(0.0F, 0.0F, 0.0F));
}
