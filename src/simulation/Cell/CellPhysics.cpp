// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "simulation/Cell/CellPhysics.hpp"
#include "simulation/Scene/ModelFile.hpp"

#include "RobotIK/Robot/Mobility/MobileBase.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "simulation/Cell/Grasp/GraspModel.hpp"

#include <algorithm>
#include <map>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Solid box inertia at the centre (kg.m^2).
static Vector3 boxInertia(Mass p_mass, Vector3 const& p_size)
{
    double const x2 = p_size.x * p_size.x;
    double const y2 = p_size.y * p_size.y;
    double const z2 = p_size.z * p_size.z;
    return { p_mass.value() * (y2 + z2) / 12.0,
             p_mass.value() * (x2 + z2) / 12.0,
             p_mass.value() * (x2 + y2) / 12.0 };
}

// -----------------------------------------------------------------------------
//! The robot that hosts the physics: the first robot, else the devices.
static RobotRuntime const& hostOf(RobotTeam const& p_team)
{
    return p_team.runtimes().empty() ? p_team.getDevices()
                                     : *p_team.runtimes().front();
}

// -----------------------------------------------------------------------------
std::string physicsPrefix(RobotTeam const& p_team, std::string_view p_id)
{
    return p_id == hostOf(p_team).robot().getId() ? std::string()
                                                  : std::string(p_id) + "/";
}

// -----------------------------------------------------------------------------
std::optional<ChainOptions::Rollers> mobileBaseOf(RobotTeam const& p_team,
                                                  EntityDesc const& p_spec)
{
    for (ActuatorDesc const& actuator : p_spec.actuators)
    {
        if (!std::holds_alternative<ActuatorDesc::MobileBase>(actuator.kind))
        {
            continue;
        }
        Robot const& robot = p_team.requireRuntime(p_spec.id).robot();
        MobileBase const& base =
            robot.requireActuator<MobileBase>(actuator.name);
        std::vector<std::string> joints;
        for (JointId const id : base.getJoints())
        {
            joints.push_back(robot.getJoints().getName(id));
        }
        return ChainOptions::Rollers{ base.getLayout(),
                                      std::move(joints),
                                      p_spec.casters };
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
RobotRuntime const& ownerOf(RobotTeam const& p_team, EntityDesc const& p_spec)
{
    std::string_view const id =
        p_spec.type == EntityDesc::Type::Robot ? std::string_view(p_spec.id)
        : p_spec.type == EntityDesc::Type::Tool && p_spec.attach
            ? std::string_view(p_spec.attach->parent)
            : std::string_view();
    RobotRuntime const* const found =
        id.empty() ? nullptr : p_team.findRuntime(id);
    return found != nullptr ? *found : hostOf(p_team);
}

// -----------------------------------------------------------------------------
//! Free boxes, container walls and grasp welds of the rigid props.
//! @return The grasp model of the rigid props, or null when there is none.
static std::unique_ptr<GraspModel>
addRigidProps(CellDesc const& p_desc,
              RobotTeam const& p_team,
              std::vector<PhysicsEntity> const& p_entities,
              MujocoBackend& p_physics)
{
    std::vector<RigidGrasp::Graspable> graspable;
    for (PhysicsEntity const& entity : p_entities)
    {
        EntityDesc const& spec = *entity.spec;
        if (spec.type != EntityDesc::Type::Prop || !isRigidProp(p_desc, spec))
        {
            continue;
        }
        double const friction = spec.friction < 0.0 ? 1.0 : spec.friction;
        Vector3 const size = spec.shape->size;
        if (spec.shape->type == ShapeDesc::Type::Box)
        {
            p_physics.addBox(
                FreeBox{ spec.id,
                         size,
                         spec.mass.value(),
                         withUnit<MomentOfInertia>(boxInertia(spec.mass, size)),
                         entity.nominal,
                         friction });
            graspable.push_back({ spec.id, 0.5 * size.z });
            continue;
        }
        // An open container: a floor and four walls, static, of the wall
        // thickness of the abstract level (scene::innerBounds).
        if (spec.randomize != decltype(spec.randomize){})
        {
            throw std::runtime_error("Prop '" + spec.id +
                                     "': a rigid container cannot be "
                                     "randomized (its walls are static)");
        }
        double const wall = ecs::CONTAINER_WALL.value();
        Pose const& at = entity.nominal;
        auto add = [&](std::string const& p_name,
                       Vector3 const& p_size,
                       Vector3 const& p_offset)
        {
            FreeBox part{ p_name,
                          p_size,
                          1.0,
                          Vector3kgm2::ZERO,
                          at * Pose{ p_offset, Quaternion{} },
                          friction };
            part.fixed = true;
            p_physics.addBox(part);
        };
        add(spec.id + "_floor",
            Vector3(size.x, size.y, wall),
            Vector3(0.0, 0.0, -0.5 * size.z + 0.5 * wall));
        add(spec.id + "_wall_x0",
            Vector3(wall, size.y, size.z),
            Vector3(-0.5 * size.x + 0.5 * wall, 0.0, 0.0));
        add(spec.id + "_wall_x1",
            Vector3(wall, size.y, size.z),
            Vector3(0.5 * size.x - 0.5 * wall, 0.0, 0.0));
        add(spec.id + "_wall_y0",
            Vector3(size.x, wall, size.z),
            Vector3(0.0, -0.5 * size.y + 0.5 * wall, 0.0));
        add(spec.id + "_wall_y1",
            Vector3(size.x, wall, size.z),
            Vector3(0.0, 0.5 * size.y - 0.5 * wall, 0.0));
    }

    if (graspable.empty())
    {
        return nullptr;
    }
    // One weld per gripper and object; the object never collides with the
    // links of the tool that holds it (the tool of another robot, a drill,
    // still touches it).
    for (EntityDesc const& holder : p_desc.entities)
    {
        for (ActuatorDesc const& actuator : holder.actuators)
        {
            auto const* const cup =
                std::get_if<ActuatorDesc::Vacuum>(&actuator.kind);
            if (cup == nullptr)
            {
                continue;
            }
            RobotRuntime const& owner = ownerOf(p_team, holder);
            std::string const link =
                physicsPrefix(p_team, owner.robot().getId()) +
                (cup->link.empty() ? owner.robot().getTool() : cup->link);
            std::vector<std::string> tool_links;
            for (PhysicsEntity const& entity : p_entities)
            {
                if (entity.spec->type == EntityDesc::Type::Tool &&
                    entity.links != nullptr &&
                    &ownerOf(p_team, *entity.spec) == &owner)
                {
                    tool_links.insert(tool_links.end(),
                                      entity.links->begin(),
                                      entity.links->end());
                }
            }
            for (RigidGrasp::Graspable const& object : graspable)
            {
                p_physics.addWeld(
                    RigidGrasp::weldName(
                        resourceName(owner.robot().getId(), actuator.name),
                        object.id),
                    link,
                    object.id);
                for (std::string const& tool_link : tool_links)
                {
                    if (tool_link != link)
                    {
                        p_physics.excludeContacts(tool_link, object.id);
                    }
                }
            }
        }
    }
    return std::make_unique<RigidGrasp>(std::move(graspable));
}

// -----------------------------------------------------------------------------
CellPhysics connectPhysics(CellDesc const& p_desc,
                           MujocoOptions p_options,
                           RobotTeam& p_team,
                           std::vector<PhysicsEntity> const& p_entities)
{
    CellPhysics result;
    if (p_desc.physics.backend == PhysicsSpec::Backend::External)
    {
        result.external = std::make_shared<ExternalWorld>();
        for (std::unique_ptr<RobotRuntime> const& robot : p_team.runtimes())
        {
            robot->connect(
                ExternalWorld::member(result.external, robot->robot().getId()));
        }
        return result;
    }
    // Rigid props rest on the ground: they need a floor.
    bool const rigid = std::ranges::any_of(
        p_desc.entities,
        [&p_desc](EntityDesc const& p_entity)
        {
            return p_entity.type == EntityDesc::Type::Prop &&
                   isRigidProp(p_desc, p_entity);
        });
    // Dynamic locomotion: the wheels roll on the floor, the base is free.
    bool const rolling =
        locomotionOf(p_desc.physics) == LocomotionFidelity::Dynamic &&
        hasMobileBase(p_desc);
    p_options.floor = p_options.floor || p_desc.floor || rigid || rolling;
    p_options.floor_friction = p_desc.floor_friction;
    std::vector<EntityDesc const*> const robots = robotsOf(p_desc);
    if (rolling && !robots.empty() && mobileBaseOf(p_team, *robots.front()))
    {
        p_options.floating_base = true; // The host chain.
    }
    auto physics = std::make_shared<MujocoBackend>(p_options);
    // The first robot is the host chain; the others stand in the world with
    // a prefix of their own, their tool with the same prefix.
    if (p_team.runtimes().empty())
    {
        // No robot: the devices of the cell host the physics and the clock.
        (void)physics->loadRobot(
            modelFile(p_team.getDevices().robot().getModel()),
            ToolMount{},
            ChainOptions{});
    }
    std::map<std::string, std::string, std::less<>> chains;
    for (EntityDesc const* robot_spec : robots)
    {
        ChainOptions chain;
        chain.pose = robot_spec->pose;
        chain.prefix = physicsPrefix(p_team, robot_spec->id);
        if (rolling)
        {
            chain.rollers = mobileBaseOf(p_team, *robot_spec);
            chain.floating = chain.rollers.has_value();
        }
        chains[robot_spec->id] = physics->loadRobot(
            robot_spec->model, toolMountOf(p_desc, robot_spec->id), chain);
        // A robot carried by another hangs from its link in one model: the
        // arm pushes on the base, and the base carries it.
        if (Attachment const* attach =
                robot_spec->attach ? &*robot_spec->attach : nullptr)
        {
            physics->attach(chains.at(attach->parent),
                            attach->parent_frame,
                            chains.at(robot_spec->id),
                            "",
                            attach->transform);
        }
    }
    for (PhysicsEntity const& entity : p_entities)
    {
        EntityDesc const& spec = *entity.spec;
        if (spec.type != EntityDesc::Type::Body)
        {
            continue;
        }
        bool const free = spec.physics == EntityDesc::Physics::Free;
        if (spec.shape)
        {
            physics->addBox(
                FreeBox{ spec.id,
                         spec.shape->size,
                         spec.mass.value(),
                         withUnit<MomentOfInertia>(
                             boxInertia(spec.mass, spec.shape->size)),
                         entity.nominal,
                         spec.friction < 0.0 ? 1.0 : spec.friction });
        }
        else
        {
            ChainOptions chain;
            chain.floating = free;
            chain.pose = entity.nominal;
            chain.friction = spec.friction;
            chain.prefix = spec.id + "/";
            (void)physics->load(spec.model, chain);
        }
    }
    result.rigid_grasp = addRigidProps(p_desc, p_team, p_entities, *physics);
    // One physics for the cell; each robot reaches it through its names.
    for (std::unique_ptr<RobotRuntime> const& robot : p_team.runtimes())
    {
        robot->connect(MujocoBackend::member(
            physics, physicsPrefix(p_team, robot->robot().getId())));
    }
    if (p_team.runtimes().empty())
    {
        p_team.getDevices().connect(
            MujocoBackend::member(physics, std::string()));
    }
    return result;
}

} // namespace robotik
