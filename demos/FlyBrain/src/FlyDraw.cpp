// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "FlyDraw.hpp"
#include "FlyPose.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Compages/Renderer/Scene/Scene.hpp"
#include "Compages/World/Components/Camera.hpp"

#include <cmath>
#include <string>

static constexpr float PI = 3.14159265358979323846F;

// -----------------------------------------------------------------------------
//! Euclidean length. The beam math stays in float, the view's unit.
static float lengthOf(compages::Vector3f const& p_vector)
{
    return std::sqrt(p_vector.x * p_vector.x + p_vector.y * p_vector.y +
                     p_vector.z * p_vector.z);
}

// -----------------------------------------------------------------------------
compages::Vector3f flyToView(robotik::Vector3 const& p_z_up)
{
    return { static_cast<float>(p_z_up.x),
             static_cast<float>(p_z_up.z),
             static_cast<float>(-p_z_up.y) };
}

// -----------------------------------------------------------------------------
void poseFlyBody(robotik::RobotRuntime& p_robot, FlySnapshot const& p_snapshot)
{
    robotik::JointSet const& joints = p_robot.robot().getJoints();
    for (auto const& [name, angle] : flyJointAngles(p_snapshot.posture))
    {
        // A simpler model without this joint can still be shown.
        if (robotik::JointId const id = joints.find(name);
            id != robotik::NO_JOINT)
        {
            p_robot.placeJoint(joints.requireRevolute(id), angle);
        }
    }
    p_robot.measureBase(flyBase(p_snapshot));
}

// -----------------------------------------------------------------------------
void aimFlyBeam(compages::world::Entity p_beam,
                compages::world::Entity p_start,
                compages::world::Entity p_end,
                robotik::Vector3 const& p_from,
                robotik::Vector3 const& p_to,
                float p_strength)
{
    // Convert the positions to the view frame.
    compages::Vector3f const from = flyToView(p_from);
    compages::Vector3f const to = flyToView(p_to);
    p_start.position(from.x, from.y, from.z).scale(0.06F);
    float const tip = 0.08F + 0.1F * p_strength;
    p_end.position(to.x, to.y, to.z).scale(tip);

    // Calculate the span of the beam.
    compages::Vector3f const delta(
        to.x - from.x, to.y - from.y, to.z - from.z);
    float const span = lengthOf(delta);
    if (span < 1.0e-4F)
    {
        p_beam.position(from.x, from.y, from.z).scale(0.001F);
        return;
    }

    // Calculate the direction of the beam.
    compages::Vector3f const direction(
        delta.x / span, delta.y / span, delta.z / span);

    // Built-in cone: tip at local +Y, base at local -Y, one unit tall.
    // The centre is the midpoint, so the tip lands on the sample and the
    // base on the eye.
    p_beam.position(
        (from.x + to.x) * 0.5F, (from.y + to.y) * 0.5F, (from.z + to.z) * 0.5F);

    // cross(+Y, direction) is the axis that carries the cone's +Y onto the
    // beam.
    compages::Vector3f const axis(direction.z, 0.0F, -direction.x);
    float const sine = lengthOf(axis);
    if (sine < 1.0e-4F)
    {
        if (direction.y < 0.0F)
        {
            p_beam.rotation(robotik::Radians(PI),
                            compages::Vector3f(1.0F, 0.0F, 0.0F));
        }
        else
        {
            p_beam.rotation(compages::Quatf(1.0F, 0.0F, 0.0F, 0.0F));
        }
    }
    else
    {
        p_beam.rotation(robotik::Radians(std::atan2(sine, direction.y)), axis);
    }
    float const diameter = 0.025F + 0.04F * p_strength;
    p_beam.scale(diameter, span, diameter);
}

// -----------------------------------------------------------------------------
compages::world::Entity mountFlyEye(compages::renderer::Scene& p_scene,
                                    robotik::RobotScene const& p_robot,
                                    std::string_view p_link,
                                    std::string_view p_name)
{
    compages::world::Entity const link = p_robot.getLink(p_link);
    if (!link)
    {
        return {};
    }

    // Columns are the camera axes in the eye frame: +X image-right, +Y up,
    // +Z opposite the look direction. -Z then falls on the optical +X.
    robotik::Quaternion const lens =
        robotik::Quaternion::fromBasis(robotik::Vector3(0.0, -1.0, 0.0),
                                       robotik::Vector3(0.0, 0.0, 1.0),
                                       robotik::Vector3(-1.0, 0.0, 0.0));

    // Create the camera.
    compages::world::Entity camera =
        p_scene.camera(std::string(p_name))
            .parent(link)
            .position(0.04F, 0.0F, 0.0F)
            .rotation(compages::Quatf(static_cast<float>(lens.w),
                                            static_cast<float>(lens.x),
                                            static_cast<float>(lens.y),
                                            static_cast<float>(lens.z)));

    // Set the camera properties.
    auto& eye = camera.get<compages::world::Camera>();
    eye.fov = units::angle::degree_t(70.0);
    eye.near_plane = 0.02F;
    eye.far_plane = 30.0F;

    return camera;
}
