// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "FlyDraw.hpp"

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
//! Set a joint position if the robot model has that joint. Ignore missing
//! joints so simpler models can still be displayed.
static void poseJoint(robotik::RobotRuntime& p_robot,
                      std::string const& p_name,
                      robotik::Radians p_angle)
{
    robotik::JointId const id = p_robot.robot().getJoints().find(p_name);
    if (id != robotik::NO_JOINT)
    {
        p_robot.placeJoint(p_robot.robot().getJoints().requireRevolute(id),
                           p_angle);
    }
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
    FlyPosture const& posture = p_snapshot.posture;

    // Compages draws with Y pointing up. Convert the fly from Z-up here. Both
    // sides use the same posture; the model file reverses the signs where
    // needed.
    for (char const* leg : FLY_LEG_NAMES)
    {
        std::string const name(leg);
        poseJoint(p_robot,
                  name + "_coxa_pitch",
                  robotik::Radians(posture.coxa_pitch));
        poseJoint(p_robot, name + "_coxa_roll", robotik::Radians(0.0));
        poseJoint(p_robot, name + "_coxa_yaw", robotik::Radians(0.0));
        poseJoint(p_robot,
                  name + "_femur_pitch",
                  robotik::Radians(posture.femur_pitch));
        poseJoint(p_robot, name + "_femur_roll", robotik::Radians(0.0));
        poseJoint(p_robot,
                  name + "_tibia_pitch",
                  robotik::Radians(posture.tibia_pitch));
        poseJoint(p_robot,
                  name + "_tarsus_pitch",
                  robotik::Radians(posture.tarsus_pitch));
    }

    // Both sides use the same posture. The model file reverses the signs where
    // needed.
    for (char const* side : { "L", "R" })
    {
        std::string const wing = std::string("wing_") + side;
        poseJoint(
            p_robot, wing + "_sweep", robotik::Radians(posture.wing_sweep));
        poseJoint(p_robot,
                  wing + "_deviation",
                  robotik::Radians(posture.wing_deviation));
        poseJoint(
            p_robot, wing + "_pitch", robotik::Radians(posture.wing_pitch));
        poseJoint(p_robot,
                  std::string("haltere_") + side + "_flap",
                  robotik::Radians(posture.haltere));
    }
    poseJoint(p_robot, "neck_yaw", robotik::Radians(posture.neck_yaw));
    poseJoint(p_robot, "neck_pitch", robotik::Radians(posture.neck_pitch));
    poseJoint(p_robot, "neck_roll", robotik::Radians(0.0));
    poseJoint(
        p_robot, "abdomen_pitch", robotik::Radians(posture.abdomen_pitch));

    // Measure the base pose.
    robotik::Pose pose;
    pose.position = robotik::Vector3(
        p_snapshot.plant.x, p_snapshot.plant.y, p_snapshot.plant.z);
    pose.rotation =
        robotik::Quaternion::fromRpy(robotik::Radians(0.0),
                                     robotik::Radians(0.0),
                                     robotik::Radians(p_snapshot.plant.yaw));
    p_robot.measureBase(robotik::BaseState{ pose, {} });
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
