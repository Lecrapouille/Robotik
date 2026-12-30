// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Viewer/RenderedCamera.hpp"

#include "RobotIK/Robot/Sensors/Image.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include "Compages/World/Components/Camera.hpp"

#include <cstring>
#include <iostream>
#include <numbers>
#include <utility>
#include <vector>

namespace robotik
{

// -----------------------------------------------------------------------------
RenderedCamera::RenderedCamera(RenderedScene& p_owner,
                               Camera const& p_camera,
                               compages::world::Entity p_link)
    : m_owner(p_owner), m_camera(p_camera)
{
    compages::renderer::Scene& scene = p_owner.scene();
    compages::world::Entity const active = scene.activeCamera();

    m_entity = scene.camera(p_camera.name()).parent(p_link);
    sync(p_camera);
    auto& lens = m_entity.get<compages::world::Camera>();
    lens.fov =
        units::angle::radian_t(p_camera.intrinsics().fov().value());
    lens.near_plane = 0.03F;
    lens.far_plane = 20.0F;
    // The robot does not see the helps drawn for the operator.
    lens.sees_helpers = false;
    if (active)
    {
        scene.activeCamera(active);
    }
}

// -----------------------------------------------------------------------------
RenderedCamera::~RenderedCamera()
{
    m_entity.destroy();
}

// -----------------------------------------------------------------------------
bool RenderedCamera::capture(Camera const& /*p_camera*/,
                             CameraFrame& p_frame) noexcept
{
    if (m_fresh)
    {
        m_fresh = false;
        // Drawn now (the scene was synced before the sample), or after the
        // steps of a pool, at the time of the capture that asked.
        bool const now = m_picture.stamp == p_frame.stamp;
        if (now || m_picture.stamp == m_asked_at)
        {
            if (!now)
            {
                p_frame.stamp = m_picture.stamp;
                p_frame.pose = m_asked_pose;
                p_frame.base = m_asked_base;
            }
            std::swap(p_frame.rgb, m_picture.rgb);
            std::swap(p_frame.depth, m_picture.depth);
            return true;
        }
        // A world no capture saw: no pose to give with it.
    }
    m_asked_at = p_frame.stamp;
    m_asked_pose = p_frame.pose;
    m_asked_base = p_frame.base;
    m_wanted = true;
    return false;
}

// -----------------------------------------------------------------------------
void RenderedCamera::render(Seconds p_now) noexcept
{
    if (!m_wanted)
    {
        return;
    }
    m_wanted = false;
    m_fresh = draw();
    m_picture.stamp = p_now;
}

// -----------------------------------------------------------------------------
void RenderedCamera::forget() noexcept
{
    m_wanted = false;
    m_fresh = false;
    m_asked_at = Seconds(-1.0);
}

// -----------------------------------------------------------------------------
bool RenderedCamera::draw() noexcept
{
    Camera const& p_camera = m_camera;
    CameraFrame& p_frame = m_picture;
    CameraIntrinsics const& intrinsics = p_camera.intrinsics();
    if (auto sized = m_target.resize(intrinsics.width, intrinsics.height);
        !sized)
    {
        std::cerr << "Robot camera: " << sized.error() << '\n';
        return false;
    }
    // The meshes and the paint go to the GPU before the first picture.
    if (auto uploaded = m_owner.upload(); !uploaded)
    {
        std::cerr << "Robot camera: " << uploaded.error() << '\n';
        return false;
    }
    sync(p_camera);
    m_owner.scene().render(m_entity, m_target);
    // RGBA, the top row first, as RobotIK images: only the alpha goes.
    auto pixels = m_target.readColor();
    if (!pixels)
    {
        return false;
    }
    std::vector<std::byte> const& bytes = pixels.value();
    p_frame.rgb.resize(intrinsics.width, intrinsics.height, PixelFormat::RGB8);
    if (bytes.size() < std::size_t(intrinsics.width) * intrinsics.height * 4U)
    {
        return false;
    }
    for (std::uint32_t y = 0; y < intrinsics.height; ++y)
    {
        auto* row = p_frame.rgb.row<std::uint8_t>(y);
        std::byte const* from =
            bytes.data() + std::size_t(y) * intrinsics.width * 4U;
        for (std::uint32_t x = 0; x < intrinsics.width; ++x)
        {
            row[3U * x] = std::to_integer<std::uint8_t>(from[4U * x]);
            row[3U * x + 1U] = std::to_integer<std::uint8_t>(from[4U * x + 1U]);
            row[3U * x + 2U] = std::to_integer<std::uint8_t>(from[4U * x + 2U]);
        }
    }
    // An RGB-D camera: the distance along the optical axis, in metres
    // (+infinity where nothing was drawn).
    if (p_camera.config().depth)
    {
        auto metres =
            m_target.readDepth(m_entity.get<compages::world::Camera>());
        if (!metres)
        {
            return false;
        }
        p_frame.depth.resize(
            intrinsics.width, intrinsics.height, PixelFormat::Depth32F);
        for (std::uint32_t y = 0; y < intrinsics.height; ++y)
        {
            std::memcpy(p_frame.depth.row<float>(y),
                        metres.value().data() +
                            std::size_t(y) * intrinsics.width,
                        std::size_t(intrinsics.width) * sizeof(float));
        }
    }
    else
    {
        p_frame.depth = Image{};
    }
    return true;
}

// -----------------------------------------------------------------------------
void RenderedCamera::sync(Camera const& p_camera)
{
    // Compages cameras look down their -Z, optical frames down their +Z.
    Pose const& mount = p_camera.config().mount;
    Quaternion const rotation =
        (mount.rotation * Quaternion::fromAngleAxis(Radians(std::numbers::pi),
                                                    { 1.0, 0.0, 0.0 }))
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

} // namespace robotik
