// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/CellDesc.hpp"

#include "RobotIK/Robot/Resources.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>

namespace robotik
{

// ----------------------------------------------------------------------------
EntityDesc const* findEntity(CellDesc const& p_world, std::string_view p_id)
{
    auto const found =
        std::ranges::find_if(p_world.entities,
                             [p_id](EntityDesc const& p_entity) noexcept
                             { return p_entity.id == p_id; });
    return found == p_world.entities.end() ? nullptr : &*found;
}

// ----------------------------------------------------------------------------
EntityDesc const& onlyRobot(CellDesc const& p_world)
{
    std::vector<EntityDesc const*> const robots = robotsOf(p_world);
    if (robots.size() != 1U)
    {
        // The readers refuse a world without robot; several robots are
        // named by their id.
        throw std::logic_error("World '" + p_world.id + "' has " +
                               std::to_string(robots.size()) + " robots (" +
                               joined(robots, ", ", &EntityDesc::id) +
                               "): name one");
    }
    return *robots.front();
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
        p_robot.empty() ? onlyRobot(p_world).id : std::string(p_robot);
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
    if (p_robot.empty() && robotsOf(p_world).size() != 1U)
    {
        return failure("World '" + p_world.id +
                       "' has several robots: name the robot of the tool");
    }
    std::string const robot_id =
        p_robot.empty() ? onlyRobot(p_world).id : std::string(p_robot);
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
//! A description error prefixed with the place it was found.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
//! The sizes and the speeds of an actor make sense.
static bool isPossible(ActorDesc const& p_actor)
{
    bool const positive =
        p_actor.height.value() > 0.0 && p_actor.walk_speed.value() > 0.0 &&
        p_actor.run_speed.value() > 0.0 && p_actor.turn_rate.value() > 0.0 &&
        p_actor.model_scale > 0.0;
    return positive && p_actor.radius.value() >= 0.0 &&
           p_actor.turn_radius.value() >= 0.0 && p_actor.fade.value() >= 0.0;
}

// -----------------------------------------------------------------------------
//! Rules that hold for one entity alone.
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
            if (!isPossible(p_spec.actor))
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
//! The attachment of one entity names a parent it can hang from.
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
        // A robot carried by another (an arm on a mobile base): one level,
        // and the carrier comes first, so it hosts the physics and its pose
        // is known before the carried robot is placed.
        if (parent->type != EntityDesc::Type::Robot)
        {
            return fail(p_entity,
                        "a robot attaches to another robot: { parent: "
                        "<robot>.<link>, transform: ... }");
        }
        if (!p_spec.attach->frame.empty())
        {
            return fail(p_entity,
                        "a carried robot lands with its base: no frame");
        }
        if (parent->attach)
        {
            return fail(p_entity,
                        "robot '" + parent->id +
                            "' is carried itself: robots nest one level");
        }
        if (parent > &p_spec)
        {
            return fail(p_entity,
                        "the carrier '" + parent->id +
                            "' must come before the robots it carries");
        }
        return success();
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

// -----------------------------------------------------------------------------
//! The robot that carries the devices of @p_spec: the robot itself, or the
//! entity a tool hangs from; empty for a tool in storage.
static std::string carrierOf(EntityDesc const& p_spec)
{
    if (p_spec.type == EntityDesc::Type::Tool)
    {
        return p_spec.attach ? p_spec.attach->parent : std::string();
    }
    return p_spec.id;
}

// ----------------------------------------------------------------------------
//! The devices fixed to the cell: no joint, no link but the world. Adds
//! their resource names to @p p_devices.
static Result<void>
validateCellDevices(CellDesc const& p_world,
                    std::string const& p_where,
                    std::map<std::string, std::string, std::less<>>& p_devices)
{
    std::string const where = p_where + ", cell";
    std::vector<std::string> names;
    for (SensorDesc const& sensor : p_world.sensors)
    {
        std::string const device = where + ", sensor '" + sensor.name + "'";
        bool const parented = (sensor.type == SensorDesc::Type::Camera &&
                               !sensor.camera.parent.empty()) ||
                              (sensor.type == SensorDesc::Type::Range &&
                               !sensor.range.parent.empty());
        if (sensor.type == SensorDesc::Type::Imu ||
            sensor.type == SensorDesc::Type::ForceTorque)
        {
            return fail(device,
                        "a sensor of the cell does not move: camera, "
                        "range or microphone");
        }
        if (parented)
        {
            return fail(device,
                        "a sensor of the cell has no parent link: its "
                        "pose is in the world frame");
        }
        names.push_back(sensor.name);
    }
    for (ActuatorDesc const& actuator : p_world.actuators)
    {
        if (!std::holds_alternative<ActuatorDesc::Speaker>(actuator.kind))
        {
            return fail(where + ", actuator '" + actuator.name + "'",
                        "the cell has no joint: a speaker only");
        }
        names.push_back(actuator.name);
    }
    for (std::string const& name : names)
    {
        if (name.empty() || name.find('.') != std::string::npos)
        {
            return fail(where, "every device needs a name without '.'");
        }
        auto const [found, inserted] = p_devices.emplace(
            resourceName(CELL_DEVICES, name), std::string(CELL_DEVICES));
        if (!inserted)
        {
            return fail(where, "device '" + name + "' is declared twice");
        }
    }
    return success();
}

// ----------------------------------------------------------------------------
bool hasMobileBase(CellDesc const& p_world)
{
    return std::ranges::any_of(
        robotsOf(p_world),
        [](EntityDesc const* p_robot)
        {
            return std::ranges::any_of(
                p_robot->actuators,
                [](ActuatorDesc const& p_actuator)
                {
                    return std::holds_alternative<ActuatorDesc::MobileBase>(
                        p_actuator.kind);
                });
        });
}

// ----------------------------------------------------------------------------
Result<void> validatePhysics(CellDesc const& p_world)
{
    std::string const where = p_world.id.empty() ? std::string("world")
                                                 : "world '" + p_world.id + "'";
    // A locomotion level speaks of mobile bases: one must exist.
    if (p_world.physics.locomotion && !hasMobileBase(p_world))
    {
        return fail(where,
                    "physics.locomotion needs a robot with a mobile base "
                    "actuator (type: mobile_base)");
    }
    if (hasMobileBase(p_world))
    {
        if (p_world.physics.backend == PhysicsSpec::Backend::External)
        {
            if (p_world.physics.locomotion)
            {
                return fail(where,
                            "physics.locomotion: another simulator moves the "
                            "mobile bases (backend: external)");
            }
        }
        else if (locomotionOf(p_world.physics) != LocomotionFidelity::Dynamic)
        {
            // Ideal and kinematic bases move outside the physics engine: a
            // body would not stop them, and they would pass through it.
            for (EntityDesc const& spec : p_world.entities)
            {
                if (spec.type == EntityDesc::Type::Body ||
                    (spec.type == EntityDesc::Type::Prop &&
                     isRigidProp(p_world, spec)))
                {
                    return fail(where + ", entity '" + spec.id + "'",
                                std::string("a mobile base with locomotion ") +
                                    toString(locomotionOf(p_world.physics)) +
                                    " moves outside the physics: it cannot "
                                    "push nor hit a physical body (use "
                                    "locomotion dynamic)");
                }
            }
        }
    }
    return success();
}

// ----------------------------------------------------------------------------
//! Every entity has an id of its own, that no device can hide.
static Result<void> validateIds(CellDesc const& p_world,
                                std::string const& p_where)
{
    std::set<std::string_view> ids;
    for (EntityDesc const& spec : p_world.entities)
    {
        if (spec.id.empty() || spec.id.find('.') != std::string::npos)
        {
            return fail(p_where, "every entity needs an id without '.'");
        }
        if (spec.id == CELL_DEVICES)
        {
            return fail(p_where,
                        "the id 'cell' is the devices of the cell "
                        "(world 'cell:'): give the entity another id");
        }
        if (!ids.insert(spec.id).second)
        {
            return fail(p_where, "entity '" + spec.id + "' is declared twice");
        }
        ROBOTIK_TRY(
            validateEntity(spec, p_where + ", entity '" + spec.id + "'"));
    }
    return success();
}

// ----------------------------------------------------------------------------
//! What an entity names in the world exists: its parent, its workpieces.
static Result<void> validateLinks(CellDesc const& p_world,
                                  std::string const& p_where)
{
    std::map<std::string, int, std::less<>> mounted;
    for (EntityDesc const& spec : p_world.entities)
    {
        std::string const entity = p_where + ", entity '" + spec.id + "'";
        if (spec.attach)
        {
            ROBOTIK_TRY(
                validateAttachment(p_world, spec, p_where, entity, mounted));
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
    return success();
}

//! The devices of a world: the entity that declares each resource, and the
//! full names behind each short name of an actuator.
struct DeviceNames
{
    std::map<std::string, std::string, std::less<>> owners{};
    std::map<std::string, std::vector<std::string>, std::less<>> actuators{};
};

// ----------------------------------------------------------------------------
//! Robots share one resource manager: a device is the resource
//! <robot>.<device>, so its name is unique on its robot (its own devices
//! and those of its mounted tool).
static Result<DeviceNames> validateDevices(CellDesc const& p_world,
                                           std::string const& p_where)
{
    DeviceNames devices;
    for (EntityDesc const& spec : p_world.entities)
    {
        std::string const carrier = carrierOf(spec);
        if (carrier.empty())
        {
            continue; // A tool in storage: its devices are not built.
        }
        auto const add = [&](std::string const& p_name) -> Result<void>
        {
            auto const [found, inserted] =
                devices.owners.emplace(resourceName(carrier, p_name), spec.id);
            return inserted ? success()
                            : fail(p_where,
                                   "device '" + p_name + "' is declared by '" +
                                       found->second + "' and by '" + spec.id +
                                       "' on the robot '" + carrier + "'");
        };
        for (ActuatorDesc const& actuator : spec.actuators)
        {
            ROBOTIK_TRY(add(actuator.name));
            devices.actuators[actuator.name].push_back(
                resourceName(carrier, actuator.name));
        }
        for (SensorDesc const& sensor : spec.sensors)
        {
            ROBOTIK_TRY(add(sensor.name));
        }
    }
    ROBOTIK_TRY(validateCellDevices(p_world, p_where, devices.owners));
    return devices;
}

// ----------------------------------------------------------------------------
//! The levels of physics name an entity, a device by its full name, or an
//! actuator that one robot only has.
static Result<void> validateOverrides(CellDesc const& p_world,
                                      DeviceNames const& p_devices)
{
    for (auto const& [id, level] : p_world.physics.overrides)
    {
        if (findEntity(p_world, id) != nullptr ||
            (p_devices.owners.contains(id) &&
             id.find('.') != std::string::npos))
        {
            continue;
        }
        auto const robots = p_devices.actuators.find(id);
        if (robots == p_devices.actuators.end())
        {
            return failure("physics.overrides: '" + id +
                           "' is no entity nor actuator of the world");
        }
        if (robots->second.size() > 1U)
        {
            return failure("physics.overrides: '" + id +
                           "' is an actuator of several robots: write " +
                           joined(robots->second));
        }
    }
    return success();
}

// ----------------------------------------------------------------------------
Result<void> validate(CellDesc const& p_world)
{
    std::string const where = p_world.id.empty() ? std::string("world")
                                                 : "world '" + p_world.id + "'";
    ROBOTIK_TRY(validateIds(p_world, where));
    // A cell without robot is a station of sensors (a camera that checks
    // parts, a test bench): it needs at least one device.
    if (robotsOf(p_world).empty() && p_world.sensors.empty() &&
        p_world.actuators.empty())
    {
        return fail(where,
                    "a robot, or a device of the cell (cell:), is required");
    }
    ROBOTIK_TRY(validateLinks(p_world, where));
    ROBOTIK_TRY_LET(devices, validateDevices(p_world, where));
    return validateOverrides(p_world, devices);
}

// -----------------------------------------------------------------------------
//! The level of an actuator: set by its full name (@c left.gripper), else
//! by its short name (@c gripper, one robot has it: checked at load).
static PhysicsFidelity actuatorFidelity(PhysicsSpec const& p_physics,
                                        std::string const& p_carrier,
                                        std::string const& p_name)
{
    std::string const full = resourceName(p_carrier, p_name);
    if (p_physics.overrides.contains(full))
    {
        return fidelityOf(p_physics, full);
    }
    return fidelityOf(p_physics, p_name);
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
                (std::holds_alternative<ActuatorDesc::Vacuum>(actuator.kind) &&
                 actuatorFidelity(physics, carrierOf(entity), actuator.name) ==
                     PhysicsFidelity::Rigid);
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
