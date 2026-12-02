// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Cell/CellDesc.hpp"

#include <algorithm>
#include <map>
#include <stdexcept>

namespace robotik
{

// ----------------------------------------------------------------------------
EntityDesc const* findEntity(CellDesc const& p_world, std::string_view p_id)
{
    auto const found = std::ranges::find_if(p_world.entities,
                                            [p_id](EntityDesc const& p_entity)
                                            { return p_entity.id == p_id; });
    return found == p_world.entities.end() ? nullptr : &*found;
}

// ----------------------------------------------------------------------------
EntityDesc const& firstRobot(CellDesc const& p_world)
{
    for (EntityDesc const& spec : p_world.entities)
    {
        if (spec.type == EntityDesc::Type::Robot)
        {
            return spec;
        }
    }
    // The readers refuse a world without robot: reaching here is a bug.
    throw std::logic_error("World '" + p_world.id + "' has no robot");
}

// ----------------------------------------------------------------------------
std::vector<EntityDesc const*> robotsOf(CellDesc const& p_world)
{
    std::vector<EntityDesc const*> result;
    for (EntityDesc const& spec : p_world.entities)
    {
        if (spec.type == EntityDesc::Type::Robot)
        {
            result.push_back(&spec);
        }
    }
    return result;
}

// ----------------------------------------------------------------------------
EntityDesc const* mountedTool(CellDesc const& p_world, std::string_view p_robot)
{
    std::string const robot =
        p_robot.empty() ? firstRobot(p_world).id : std::string(p_robot);
    for (EntityDesc const& spec : p_world.entities)
    {
        if (spec.type == EntityDesc::Type::Tool && spec.attach &&
            spec.attach->parent == robot)
        {
            return &spec;
        }
    }
    return nullptr;
}

// ----------------------------------------------------------------------------
ToolMount toolMountOf(CellDesc const& p_world, std::string_view p_robot)
{
    ToolMount mount;
    EntityDesc const* tool = mountedTool(p_world, p_robot);
    if (tool == nullptr)
    {
        return mount;
    }
    mount.urdf = tool->model;
    if (!tool->attach->parent_frame.empty())
    {
        mount.flange = tool->attach->parent_frame;
    }
    if (!tool->attach->frame.empty())
    {
        mount.mount = tool->attach->frame;
    }
    return mount;
}

// ----------------------------------------------------------------------------
Result<void>
mountTool(CellDesc& p_world, std::string_view p_id, std::string_view p_robot)
{
    std::string const robot_id =
        p_robot.empty() ? firstRobot(p_world).id : std::string(p_robot);
    EntityDesc const* owner = findEntity(p_world, robot_id);
    if (owner == nullptr || owner->type != EntityDesc::Type::Robot)
    {
        return failure("World '" + p_world.id + "' has no robot '" + robot_id +
                       "'");
    }
    EntityDesc* chosen = nullptr;
    if (!p_id.empty())
    {
        for (EntityDesc& spec : p_world.entities)
        {
            if (spec.id == p_id && spec.type == EntityDesc::Type::Tool)
            {
                chosen = &spec;
            }
        }
        if (chosen == nullptr)
        {
            return failure("World '" + p_world.id + "' has no tool '" +
                           std::string(p_id) + "'");
        }
    }
    for (EntityDesc& spec : p_world.entities)
    {
        if (spec.type == EntityDesc::Type::Tool && spec.attach &&
            (spec.attach->parent == robot_id || &spec == chosen))
        {
            spec.attach.reset();
        }
    }
    if (chosen != nullptr)
    {
        ToolMount const defaults;
        chosen->attach = Attachment{ robot_id,
                                     defaults.flange,
                                     defaults.mount,
                                     Pose{ Vector3::ZERO, Quaternion{} } };
    }
    return success();
}

// -----------------------------------------------------------------------------
/// A description error prefixed with the place it was found.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
/// Rules that hold for one entity alone.
static Result<void> validateEntity(EntityDesc const& p_spec,
                                   std::string const& p_where)
{
    switch (p_spec.type)
    {
        case EntityDesc::Type::Robot:
        case EntityDesc::Type::Tool:
            if (p_spec.model.empty())
            {
                return fail(p_where, "a robot or a tool needs a URDF model");
            }
            break;
        case EntityDesc::Type::Body:
            if (p_spec.shape && p_spec.shape->type != ShapeDesc::Type::Box)
            {
                return fail(p_where, "a body shape must be a box");
            }
            if (p_spec.shape && p_spec.physics == EntityDesc::Physics::Fixed)
            {
                return fail(p_where, "a primitive body must be free");
            }
            break;
        case EntityDesc::Type::Prop:
            if (!p_spec.shape || p_spec.physics != EntityDesc::Physics::None)
            {
                return fail(p_where, "a prop is a shape without physics");
            }
            break;
        case EntityDesc::Type::Actor:
        {
            if (p_spec.physics != EntityDesc::Physics::None || p_spec.attach)
            {
                return fail(p_where,
                            "an actor has no physics and no attach: the story "
                            "moves it");
            }
            if (p_spec.shape && p_spec.shape->type != ShapeDesc::Type::Box)
            {
                return fail(p_where, "an actor shape must be a box");
            }
            ActorDesc const& actor = p_spec.actor;
            if (!(actor.height.value() > 0.0) ||
                !(actor.radius.value() >= 0.0) ||
                !(actor.walk_speed.value() > 0.0) ||
                !(actor.run_speed.value() > 0.0) ||
                !(actor.turn_rate.value() > 0.0) ||
                !(actor.turn_radius.value() >= 0.0) ||
                !(actor.model_scale > 0.0) || !(actor.fade.value() >= 0.0))
            {
                return fail(
                    p_where,
                    "actor: height, speeds, turn_rate and model_scale must be "
                    "positive; radius, turn_radius and fade not negative");
            }
            break;
        }
    }
    if (p_spec.type != EntityDesc::Type::Robot &&
        p_spec.type != EntityDesc::Type::Tool &&
        (!p_spec.sensors.empty() || !isEmpty(p_spec.home)))
    {
        return fail(p_where,
                    "only robots and tools carry sensors or a home posture");
    }
    return success();
}

// -----------------------------------------------------------------------------
/// The attachment of one entity names a parent it can hang from.
static Result<void>
validateAttachment(CellDesc const& p_world,
                   EntityDesc const& p_spec,
                   std::string const& p_where,
                   std::string const& p_entity,
                   std::map<std::string, int, std::less<>>& p_mounted)
{
    EntityDesc const* parent = findEntity(p_world, p_spec.attach->parent);
    if (parent == nullptr || parent == &p_spec)
    {
        return fail(p_entity,
                    "attach.parent '" + p_spec.attach->parent +
                        "' is not another entity");
    }
    if (p_spec.type == EntityDesc::Type::Tool)
    {
        // Mounting links can have custom names; see ToolMount. A missing link
        // is reported when the robot loads.
        if (parent->type != EntityDesc::Type::Robot)
        {
            return fail(p_entity,
                        "a tool attaches to a robot: { parent: "
                        "<robot>.flange, frame: tool_mount }");
        }
        if (++p_mounted[parent->id] > 1)
        {
            return fail(p_where,
                        "only one tool can be mounted on robot '" + parent->id +
                            "'");
        }
        return success();
    }
    if (p_spec.type == EntityDesc::Type::Robot)
    {
        return fail(p_entity, "a robot cannot be attached; give it a pose");
    }
    if (!p_spec.attach->frame.empty())
    {
        return fail(p_entity,
                    "only tools land a frame of their own on the parent");
    }
    if (parent->type == EntityDesc::Type::Tool)
    {
        return fail(p_entity, "cannot attach to a tool");
    }
    if (parent->attach && parent->type != EntityDesc::Type::Robot)
    {
        if (EntityDesc const* grand =
                findEntity(p_world, parent->attach->parent);
            grand != nullptr && grand->attach)
        {
            return fail(p_entity, "attachments nest two levels at most");
        }
    }
    return success();
}

// ----------------------------------------------------------------------------
Result<void> validate(CellDesc const& p_world)
{
    std::string const where = p_world.id.empty() ? std::string("world")
                                                 : "world '" + p_world.id + "'";
    for (std::size_t i = 0; i < p_world.entities.size(); ++i)
    {
        EntityDesc const& spec = p_world.entities[i];
        if (spec.id.empty() || spec.id.find('.') != std::string::npos)
        {
            return fail(where, "every entity needs an id without '.'");
        }
        for (std::size_t j = 0; j < i; ++j)
        {
            if (p_world.entities[j].id == spec.id)
            {
                return fail(where,
                            "entity '" + spec.id + "' is declared twice");
            }
        }
        ROBOTIK_TRY(validateEntity(spec, where + ", entity '" + spec.id + "'"));
    }
    if (robotsOf(p_world).empty())
    {
        return fail(where, "an entity of type robot is required");
    }

    std::map<std::string, int, std::less<>> mounted;
    for (EntityDesc const& spec : p_world.entities)
    {
        std::string const entity = where + ", entity '" + spec.id + "'";
        if (spec.attach)
        {
            ROBOTIK_TRY(
                validateAttachment(p_world, spec, where, entity, mounted));
        }
        // What a tool works on is another entity of the world.
        if (!spec.touches.empty() && spec.type != EntityDesc::Type::Tool)
        {
            return fail(entity, "only a tool touches its workpieces");
        }
        for (std::string const& id : spec.touches)
        {
            if (findEntity(p_world, id) == nullptr || id == spec.id)
            {
                return fail(entity,
                            "touches '" + id +
                                "', which is not another entity");
            }
        }
    }

    // Robots share one resource manager: device names are unique in the world.
    std::map<std::string, std::string, std::less<>> devices;
    for (EntityDesc const& spec : p_world.entities)
    {
        std::vector<std::string> names;
        for (ActuatorDesc const& actuator : spec.actuators)
        {
            names.push_back(actuator.name);
        }
        for (SensorDesc const& sensor : spec.sensors)
        {
            names.push_back(sensor.name);
        }
        for (std::string const& name : names)
        {
            auto const [found, inserted] = devices.emplace(name, spec.id);
            if (!inserted && found->second != spec.id)
            {
                return fail(where,
                            "device '" + name + "' is declared by '" +
                                found->second + "' and by '" + spec.id +
                                "': names are unique in the world");
            }
        }
    }
    for (auto const& [id, level] : p_world.physics.overrides)
    {
        bool known = findEntity(p_world, id) != nullptr;
        for (EntityDesc const& entity : p_world.entities)
        {
            for (ActuatorDesc const& actuator : entity.actuators)
            {
                known = known || actuator.name == id;
            }
        }
        if (!known)
        {
            return failure("physics.overrides: '" + id +
                           "' is no entity nor actuator of the world");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
bool isRigidProp(CellDesc const& p_world, EntityDesc const& p_prop)
{
    PhysicsSpec const& physics = p_world.physics;
    if (p_prop.type != EntityDesc::Type::Prop || !p_prop.shape)
    {
        return false;
    }
    if (fidelityOf(physics, p_prop.id) == PhysicsFidelity::Rigid)
    {
        return true;
    }
    bool const box = p_prop.shape->type == ShapeDesc::Type::Box;
    bool rigid_gripper = false;
    bool rigid_box = false;
    for (EntityDesc const& entity : p_world.entities)
    {
        for (ActuatorDesc const& actuator : entity.actuators)
        {
            rigid_gripper =
                rigid_gripper ||
                (actuator.type == ActuatorDesc::Type::Vacuum &&
                 fidelityOf(physics, actuator.name) == PhysicsFidelity::Rigid);
        }
        rigid_box = rigid_box ||
                    (entity.type == EntityDesc::Type::Prop && entity.shape &&
                     entity.shape->type == ShapeDesc::Type::Box &&
                     fidelityOf(physics, entity.id) == PhysicsFidelity::Rigid);
    }
    // A box a rigid gripper may take; a container a rigid object may fall in.
    return box ? rigid_gripper : (rigid_gripper || rigid_box);
}

} // namespace robotik
