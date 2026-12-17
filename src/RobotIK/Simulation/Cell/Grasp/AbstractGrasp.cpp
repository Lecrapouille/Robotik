// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/Grasp/GraspModel.hpp"

#include "RobotIK/Simulation/Cell/Grasp/ContainerBounds.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include "Compages/World/Entity.hpp"
#include "Compages/World/World.hpp"
#include "RobotIK/Common/Math.hpp"

#include <algorithm>
#include <optional>

namespace robotik
{

static constexpr Length VACUUM_CONTACT_DISTANCE{ 0.02 };
static constexpr Length RELEASE_FLOOR_LIFT{ 1e-4 };
//! Extra reach beyond the outer walls when choosing a bin to drop into.
static constexpr Length OUTER_FOOTPRINT_SLACK{ 0.05 };

// -----------------------------------------------------------------------------
static Vector3 positionOf(compages::world::Entity p_entity)
{
    auto const at = p_entity.position();
    return { at.x, at.y, at.z };
}

// -----------------------------------------------------------------------------
//! Bodies of the physics backend are not props: suction does not move them.
static bool simulated(compages::world::Entity p_entity)
{
    return p_entity.find<ecs::PhysicsBody>() != nullptr ||
           p_entity.find<ecs::Decoration>() != nullptr;
}

// -----------------------------------------------------------------------------
//! Height of the support below @p_at: a container floor or the ground (z = 0).
static Length supportBelow(compages::world::World& p_world, Vector3 const& p_at)
{
    Length floor{ 0.0 };
    p_world.each<ecs::Shape>(
        [&floor, &p_at](compages::world::Entity p_entity,
                        ecs::Shape const& p_object)
        {
            if (simulated(p_entity))
            {
                return;
            }
            Vector3 const center = positionOf(p_entity);
            if (std::optional<scene::ContainerInner> const inner =
                    scene::innerBounds(p_object, center))
            {
                if (scene::insideInner(*inner, p_at))
                {
                    floor = std::max(floor, Length(inner->floor_z));
                }
            }
        });
    return floor;
}

// -----------------------------------------------------------------------------
//! Final pose after vacuum off: the nearest open box under the object, or the
//! support below it (container floor, otherwise the ground).
static Vector3 settle(compages::world::World& p_world,
                      compages::world::Entity p_held,
                      Vector3 p_at)
{
    ecs::Shape const* shape = p_held.find<ecs::Shape>();
    if (shape == nullptr)
    {
        return p_at;
    }
    double const half_z = (shape->size[2] * 0.5).value();
    std::optional<Vector3> best;
    double best_distance = 0.0;
    p_world.each<ecs::Shape>(
        [&](compages::world::Entity p_entity, ecs::Shape const& p_object)
        {
            if (p_entity.id() == p_held.id() || simulated(p_entity))
            {
                return;
            }
            Vector3 const center = positionOf(p_entity);
            std::optional<Vector3> const pose =
                scene::dropInto(p_object,
                                center,
                                p_at,
                                Length(half_z),
                                RELEASE_FLOOR_LIFT,
                                OUTER_FOOTPRINT_SLACK);
            if (!pose)
            {
                return;
            }
            double const dx = p_at.x - center.x;
            double const dy = p_at.y - center.y;
            double const distance = dx * dx + dy * dy;
            if (!best || distance < best_distance)
            {
                best = *pose;
                best_distance = distance;
            }
        });
    if (best)
    {
        return *best;
    }
    p_at.z = (supportBelow(p_world, p_at) + Length(half_z)).value();
    return p_at;
}

// -----------------------------------------------------------------------------
//! Nearest graspable cube whose top or bottom face is within
//! @ref VACUUM_CONTACT_DISTANCE: a cup takes it from above or from below.
static compages::world::EntityId touched(compages::world::World& p_world,
                                         Vector3 const& p_tip)
{
    compages::world::EntityId found{};
    Length best = VACUUM_CONTACT_DISTANCE;
    p_world.each<ecs::Shape>(
        [&](compages::world::Entity p_entity, ecs::Shape const& p_object)
        {
            if (p_object.type != ecs::Shape::Type::BOX || simulated(p_entity))
            {
                return;
            }
            Vector3 const center = positionOf(p_entity);
            Vector3 const half(0.0, 0.0, (p_object.size[2] * 0.5).value());
            Length const gap{ std::min((center + half - p_tip).norm(),
                                       (center - half - p_tip).norm()) };
            if (gap <= best)
            {
                best = gap;
                found = p_entity.id();
            }
        });
    return found;
}

// -----------------------------------------------------------------------------
void HeldObjects::hold(RobotRuntime& p_robot,
                       VacuumGripper& p_gripper,
                       compages::world::EntityId p_object)
{
    if (!p_object.valid())
    {
        drop(p_robot, p_gripper);
        return;
    }
    m_held[&p_gripper] = p_object;
    p_robot.measureHolding(p_gripper, true);
}

// -----------------------------------------------------------------------------
void HeldObjects::drop(RobotRuntime& p_robot, VacuumGripper& p_gripper)
{
    m_held.erase(&p_gripper);
    p_robot.measureHolding(p_gripper, false);
}

// -----------------------------------------------------------------------------
void AbstractGrasp::update(RobotRuntime& p_robot,
                         compages::world::World& p_world,
                         HeldObjects& p_held)
{
    compages::world::World& world = p_world;
    ActuatorSet& actuators = p_robot.robot().getActuators();
    for (std::size_t i = 0; i < actuators.countDevices(); ++i)
    {
        auto* gripper = dynamic_cast<VacuumGripper*>(&actuators[i]);
        if (gripper == nullptr)
        {
            continue;
        }

        compages::world::EntityId held_id = p_held.of(*gripper);
        if (held_id.valid() && !world.alive(held_id))
        {
            p_held.drop(p_robot, *gripper);
            held_id = {};
        }
        // An object of the physics backend is the job of another model.
        if (held_id.valid() && simulated(world.entity(held_id)))
        {
            continue;
        }

        if (gripper->isSuctionOn() && !held_id.valid())
        {
            held_id = touched(world,
                              p_robot.getTrueBase().pose *
                                  gripper->getTip(p_robot.robot()));
            p_held.hold(p_robot, *gripper, held_id);
        }
        else if (!gripper->isSuctionOn() && held_id.valid())
        {
            compages::world::Entity held = world.entity(held_id);
            p_held.drop(p_robot, *gripper);
            held_id = {};
            Vector3 at = positionOf(held);
            at = settle(world, held, at);
            held.position(static_cast<float>(at.x),
                          static_cast<float>(at.y),
                          static_cast<float>(at.z));
        }

        if (held_id.valid())
        {
            compages::world::Entity held = world.entity(held_id);
            ecs::Shape const* shape = held.find<ecs::Shape>();
            if (shape == nullptr)
            {
                continue;
            }
            Length const half = shape->size[2] * 0.5;
            Vector3 const center = p_robot.getTrueBase().pose *
                                   gripper->getTip(p_robot.robot(), half);
            held.position(static_cast<float>(center.x),
                          static_cast<float>(center.y),
                          static_cast<float>(center.z));
        }
    }
}

} // namespace robotik
