// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/Mujoco/MujocoRollers.hpp"

#include "RobotIK/Simulation/Backends/Mujoco/MujocoTools.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace robotik
{

// Rollers turn freely on their axle.
static constexpr double ROLLER_ARMATURE = 1e-5;
static constexpr double ROLLER_DAMPING = 1e-4;
static constexpr double ROLLER_MASS = 0.02;
// Roller radius per metre of wheel radius, and length margin so the
// rollers of a wheel overlap and its rim stays round.
static constexpr double ROLLER_THICKNESS = 0.22;
static constexpr double ROLLER_OVERLAP = 1.15;
// A ball caster slides: this friction wins over the floor (geom priority).
static constexpr double CASTER_FRICTION = 0.01;
// A layout and its URDF may differ by this much at most.
static constexpr double WHEEL_TOLERANCE = 0.01;

using compages::vector::cross;
using compages::vector::dot;
using compages::vector::normalize;

//! A wheel in the frame of the base, checked against the layout.
struct Hub
{
    std::string joint;
    mjsBody* body = nullptr;
    Pose from_base;      //!< Pose of the base in the frame of the hub.
    Vector3 centre;      //!< Where the axle crosses the wheel.
    Vector3 axis;        //!< Direction of the axle.
    double along = 0.0;  //!< Share of the push along the rolling direction.
    double across = 0.0; //!< Share of the push along the axle.
};

// -----------------------------------------------------------------------------
//! The shapes of the caster links slide on the floor.
static void slideCasters(mjSpec* p_host,
                         std::vector<std::string> const& p_casters,
                         std::string const& p_prefix)
{
    for (std::string const& caster : p_casters)
    {
        mjsBody* const body = mjs_findBody(p_host, (p_prefix + caster).c_str());
        if (body == nullptr)
        {
            throw std::runtime_error("MuJoCo: no caster link '" + p_prefix +
                                     caster + "'");
        }
        forEachGeom(body,
                    [](mjsGeom& p_geom) noexcept
                    {
                        p_geom.friction[0] = CASTER_FRICTION;
                        p_geom.priority = 1;
                    });
    }
}

// -----------------------------------------------------------------------------
//! Finds a wheel and checks that it is where the layout puts it.
static Hub hubOf(mjSpec* p_host,
                 mjModel const& p_probe,
                 mjData const& p_rest,
                 WheelLayout::Wheel const& p_wheel,
                 std::string const& p_joint,
                 Pose const& p_base)
{
    std::string const named = "MuJoCo: wheel joint '" + p_joint + "'";
    int const joint = mj_name2id(&p_probe, mjOBJ_JOINT, p_joint.c_str());
    if (joint < 0 || p_probe.jnt_type[joint] != mjJNT_HINGE)
    {
        throw std::runtime_error("MuJoCo: no wheel joint '" + p_joint + "'");
    }
    int const id = p_probe.jnt_bodyid[joint];
    Hub hub;
    hub.joint = p_joint;
    hub.body = mjs_findBody(p_host, mj_id2name(&p_probe, mjOBJ_BODY, id));
    hub.from_base = poseOf(p_rest, id).inverse() * p_base;
    hub.centre = p_base.inverse() * vectorAt(p_rest.xanchor, joint);
    hub.axis =
        normalize(p_base.rotation.conjugate() * vectorAt(p_rest.xaxis, joint));

    double const away = std::hypot(hub.centre.x - p_wheel.x.value(),
                                   hub.centre.y - p_wheel.y.value());
    if (away > WHEEL_TOLERANCE)
    {
        throw std::runtime_error(
            named + " is " + std::to_string(std::lround(away * 1000.0)) +
            " mm away from where the mobile base puts its wheel");
    }
    if (std::abs(hub.axis.z) > 0.1)
    {
        throw std::runtime_error(named + " does not turn on a horizontal axle");
    }
    // A positive turn drives the base along `rolling`; the rollers
    // transmit only along `share`, the direction the layout gives.
    Vector3 const rolling = normalize(cross(Vector3(0.0, 0.0, -1.0), hub.axis));
    Vector3 const share =
        normalize(Vector3(p_wheel.forward, p_wheel.lateral, 0.0));
    hub.along = dot(share, rolling);
    hub.across = dot(share, hub.axis);
    if (!(hub.along >= 0.1))
    {
        throw std::runtime_error(
            named + " turns the other way than the mobile base expects");
    }
    return hub;
}

// -----------------------------------------------------------------------------
//! Adds a shape that touches the floor and the world, never the other
//! rollers. MuJoCo keeps the larger friction of two geoms: the floor, or the
//! other body, decides.
static mjsGeom& addRollingGeom(mjsBody* p_body, mjtGeom p_type)
{
    mjsGeom& geom = *mjs_addGeom(p_body, nullptr);
    geom.type = p_type;
    geom.contype = 2;
    geom.conaffinity = 1;
    std::fill_n(geom.friction, 3, 0.0);
    return geom;
}

// -----------------------------------------------------------------------------
//! A normal wheel: one tyre, it does not slide sideways.
static void addTyre(Hub const& p_hub, double p_radius)
{
    mjsGeom& tyre = addRollingGeom(p_hub.body, mjGEOM_CYLINDER);
    tyre.size[0] = p_radius;
    tyre.size[1] = ROLLER_THICKNESS * p_radius;
    put(p_hub.from_base * p_hub.centre, tyre.pos);
    put(Quaternion::fromTo(Vector3::UNIT_Z,
                           p_hub.from_base.rotation * p_hub.axis),
        tyre.quat);
}

// -----------------------------------------------------------------------------
//! One roller, at @p p_angle on the rim from its lowest point.
static void addRoller(Hub const& p_hub,
                      std::string const& p_name,
                      double p_radius,
                      double p_length,
                      double p_angle)
{
    Vector3 const down(0.0, 0.0, -1.0);
    double const thickness = ROLLER_THICKNESS * p_radius;
    Vector3 const normal =
        down * std::cos(p_angle) + cross(p_hub.axis, down) * std::sin(p_angle);
    Vector3 const tangent = cross(normal, p_hub.axis);
    Vector3 const axis =
        p_hub.from_base.rotation *
        normalize(tangent * p_hub.along + p_hub.axis * p_hub.across);

    mjsBody* const body = mjs_addBody(p_hub.body, nullptr);
    mjs_setName(body->element, p_name.c_str());
    put(p_hub.from_base * (p_hub.centre + normal * (p_radius - thickness)),
        body->pos);
    mjsJoint* const hinge = mjs_addJoint(body, nullptr);
    mjs_setName(hinge->element, p_name.c_str());
    hinge->type = mjJNT_HINGE;
    put(axis, hinge->axis);
    hinge->armature = ROLLER_ARMATURE;
    hinge->damping[0] = ROLLER_DAMPING;
    mjsGeom& geom = addRollingGeom(body, mjGEOM_ELLIPSOID);
    geom.size[0] = geom.size[1] = thickness;
    geom.size[2] = p_length;
    put(Quaternion::fromTo(Vector3::UNIT_Z, axis), geom.quat);
    geom.mass = ROLLER_MASS;
}

// -----------------------------------------------------------------------------
void addRollers(mjSpec* p_host,
                mjModel const& p_probe,
                mjData const& p_rest,
                ChainOptions::Rollers const& p_rollers,
                std::string const& p_prefix,
                int p_root,
                RollerJoints& p_joints)
{
    WheelLayout const& layout = p_rollers.layout;
    int const count = p_rollers.count;
    if (p_rollers.joints.size() != layout.countWheels())
    {
        throw std::runtime_error(
            "MuJoCo: the rollers need one joint per wheel");
    }
    if (count < 3)
    {
        throw std::runtime_error("MuJoCo: a wheel needs three rollers or more");
    }
    slideCasters(p_host, p_rollers.casters, p_prefix);

    char const* const deck = mj_id2name(&p_probe, mjOBJ_BODY, p_root);
    Pose const base = poseOf(p_rest, p_root);
    for (std::size_t k = 0; k < layout.countWheels(); ++k)
    {
        WheelLayout::Wheel const& wheel = layout.getWheel(k);
        Hub const hub = hubOf(p_host,
                              p_probe,
                              p_rest,
                              wheel,
                              p_prefix + p_rollers.joints[k],
                              base);
        p_joints.hubs.push_back(hub.joint);
        double const radius = wheel.radius.value();
        if (wheel.kind == WheelLayout::Wheel::Kind::Fixed)
        {
            addTyre(hub, radius);
            continue;
        }
        double const length = ROLLER_OVERLAP * std::numbers::pi * radius /
                              (count * std::max(hub.along, 0.3));
        for (int i = 0; i < count; ++i)
        {
            std::string const name = hub.joint + "_roller" + std::to_string(i);
            addRoller(
                hub, name, radius, length, 2.0 * std::numbers::pi * i / count);
            // The deck sits above the rollers: no contact with it.
            mjsExclude* const exclude = mjs_addExclude(p_host);
            mjs_setString(exclude->bodyname1, deck);
            mjs_setString(exclude->bodyname2, name.c_str());
            p_joints.passive.push_back(name);
        }
    }
}

} // namespace robotik
