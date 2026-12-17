// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Cell/RoboticCell.hpp"

#include "RobotIK/Backends/Mujoco/MujocoBackend.hpp"
#include "RobotIK/Cell/Grasp/ContainerBounds.hpp"
#include "RobotIK/Cell/Grasp/GraspModel.hpp"
#include "RobotIK/Common/SExpression.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Components/Objects.hpp"
#include "RobotIK/Robot/Kinematics.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"

#include "Compages/World/World.hpp"

#include <pugixml.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <unistd.h>

#define ON_TOLERANCE_M 0.005
#define JOINT_LIMIT_TOLERANCE 1e-3
//! Name of the Z-up frame entity the world entities hang from.
#define WORLD_FRAME_ENTITY "robotik.world"

namespace robotik
{

// -----------------------------------------------------------------------------
//! Shape of @p_spec, which must have a @c shape: section.
[[nodiscard]] static ecs::Shape shapeOf(EntityDesc const& p_spec)
{
    ecs::Shape object;
    object.name = p_spec.id;
    object.type = p_spec.shape->type == ShapeDesc::Type::Container
                      ? ecs::Shape::Type::CONTAINER
                      : ecs::Shape::Type::BOX;
    object.size = { Length(p_spec.shape->size.x),
                    Length(p_spec.shape->size.y),
                    Length(p_spec.shape->size.z) };
    object.color = p_spec.shape->color;
    return object;
}

// -----------------------------------------------------------------------------
//! Reads an entity position as a double vector.
static Vector3 positionOf(compages::world::Entity p_entity)
{
    auto const at = p_entity.position();
    return { static_cast<double>(at.x),
             static_cast<double>(at.y),
             static_cast<double>(at.z) };
}

// -----------------------------------------------------------------------------
//! Converts a double vector to the float vector the scene stores.
static compages::Vector3f toFloat(Vector3 const& p_v)
{
    return { static_cast<float>(p_v.x),
             static_cast<float>(p_v.y),
             static_cast<float>(p_v.z) };
}

// -----------------------------------------------------------------------------
//! Converts a double quaternion to the float quaternion the scene stores.
static compages::Quatf toFloat(Quaternion const& p_q)
{
    return { static_cast<float>(p_q.w),
             static_cast<float>(p_q.x),
             static_cast<float>(p_q.y),
             static_cast<float>(p_q.z) };
}

//! Robot parts and their root: the part that is not a child of a joint.
struct UrdfLinks
{
    std::string root;
    std::unordered_set<std::string> names;
};

// -----------------------------------------------------------------------------
//! Read each part name and its centre-of-mass reference from a robot model
//! file.
static UrdfLinks readLinks(std::filesystem::path const& p_urdf)
{
    pugi::xml_document document;
    if (!document.load_file(p_urdf.string().c_str()))
    {
        throw std::runtime_error("Cannot parse URDF '" + p_urdf.string() + "'");
    }
    pugi::xml_node const robot = document.child("robot");
    UrdfLinks links;
    std::unordered_set<std::string> children;
    for (pugi::xml_node joint : robot.children("joint"))
    {
        children.insert(joint.child("child").attribute("link").as_string());
    }
    for (pugi::xml_node link : robot.children("link"))
    {
        std::string name = link.attribute("name").as_string();
        if (links.root.empty() && !children.contains(name))
        {
            links.root = name;
        }
        links.names.insert(std::move(name));
    }
    return links;
}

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
//! While the vacuum holds a prop, flag wall penetration (counts as a robot
//! collision). Sticky until @ref RoboticCell::reset.
static void trackPropPenetration(RobotRuntime& p_robot,
                                 compages::world::World& p_world,
                                 HeldObjects const& p_held,
                                 bool& p_flag)
{
    if (p_flag)
    {
        return;
    }
    VacuumGripper const* gripper =
        p_robot.robot().getActuators().findFirst<VacuumGripper>();
    if (gripper == nullptr || !gripper->isHolding())
    {
        return;
    }
    compages::world::World& world = p_world;
    compages::world::EntityId const held_id = p_held.of(*gripper);
    if (!world.alive(held_id))
    {
        return;
    }
    compages::world::Entity const held = world.entity(held_id);
    ecs::Shape const* prop = held.find<ecs::Shape>();
    if (prop == nullptr || held.find<ecs::PhysicsBody>() != nullptr)
    {
        return; // A rigid body: the physics sees its contacts.
    }
    Vector3 const at = positionOf(held);
    Vector3 const half = scene::halfExtents(*prop);
    world.each<ecs::Shape>(
        [&](compages::world::Entity p_entity, ecs::Shape const& p_object)
        {
            if (p_flag || p_object.type != ecs::Shape::Type::CONTAINER ||
                p_entity.id() == held.id() ||
                p_entity.find<ecs::PhysicsBody>() != nullptr ||
                p_entity.find<ecs::Decoration>() != nullptr)
            {
                return;
            }
            if (scene::penetratesContainer(
                    p_object, positionOf(p_entity), at, half))
            {
                p_flag = true;
            }
        });
}

// -----------------------------------------------------------------------------
//! "easel.canvas_mount" -> { "easel", "canvas_mount" }.
static std::pair<std::string_view, std::string_view>
splitReference(std::string_view p_reference)
{
    std::size_t const dot = p_reference.find('.');
    if (dot == std::string_view::npos)
    {
        return { p_reference, {} };
    }
    return { p_reference.substr(0, dot), p_reference.substr(dot + 1U) };
}

// -----------------------------------------------------------------------------
//! Angle in radians between two orientations.
static double angleBetween(Quaternion const& p_a, Quaternion const& p_b)
{
    double const dot =
        std::abs(p_a.w * p_b.w + p_a.x * p_b.x + p_a.y * p_b.y + p_a.z * p_b.z);
    return 2.0 * std::acos(std::min(1.0, dot));
}

// -----------------------------------------------------------------------------
//! Half the extents of an entity shape, or zero when it has none.
static Vector3 halfSize(EntityDesc const& p_spec)
{
    return p_spec.shape ? Vector3(0.5 * p_spec.shape->size.x,
                                  0.5 * p_spec.shape->size.y,
                                  0.5 * p_spec.shape->size.z)
                        : Vector3::ZERO;
}

// ----------------------------------------------------------------------------
compages::world::EntityId
RoboticCell::held(VacuumGripper const& p_gripper) const
{
    return m_held->of(p_gripper);
}

// -----------------------------------------------------------------------------
//! The model of the devices fixed to the cell: one link, no joint. Written
//! once per process in the folder of temporary files, since the runtime
//! reads a model from a file.
static std::filesystem::path const& cellModel()
{
    static std::filesystem::path const path = []
    {
        std::filesystem::path const folder =
            std::filesystem::temp_directory_path();
        std::filesystem::path const file = folder / "robotik-cell-1.urdf";
        if (!std::filesystem::exists(file))
        {
            // Another process may write it too: same text, atomic rename.
            std::filesystem::path const draft =
                folder /
                ("robotik-cell-1." + std::to_string(::getpid()) + ".urdf");
            {
                std::ofstream out(draft);
                out << "<?xml version=\"1.0\"?>\n"
                       "<robot name=\"cell\">\n"
                       "  <link name=\"cell_base\"/>\n"
                       "</robot>\n";
            }
            std::filesystem::rename(draft, file);
        }
        return file;
    }();
    return path;
}

// -----------------------------------------------------------------------------
RoboticCell::RoboticCell(compages::world::World& p_world,
                         CellDesc p_desc,
                         SceneView* p_view)
    : m_world(p_world),
      m_desc(std::move(p_desc)),
      m_view(p_view),
      m_resources(std::make_shared<ResourceManager>()),
      m_robots(
          [&]()
          {
              // Before any robot: an empty world would leave no first one.
              robotik::require(validate(m_desc));
              std::vector<std::unique_ptr<RobotRuntime>> robots;
              for (EntityDesc const* spec : robotsOf(m_desc))
              {
                  robots.push_back(std::make_unique<RobotRuntime>(
                      spec->model,
                      toolMountOf(m_desc, spec->id),
                      m_resources));
                  robots.back()->setId(spec->id);
              }
              return robots;
          }()),
      m_held(std::make_unique<HeldObjects>())
{
    m_queries = builtinQueries();
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        m_runtime_views.push_back(robot.get());
        m_robot_views.push_back(&robot->robot());
        m_scenes.push_back(
            std::make_unique<RobotScene>(p_world, *robot, p_view));
    }
    // The devices fixed to the cell: a robot without joints nor backend.
    m_devices = std::make_unique<RobotRuntime>(
        cellModel(), ToolMount{}, m_resources);
    m_devices->setId(std::string(CELL_DEVICES));
    m_devices_scene = std::make_unique<RobotScene>(p_world, *m_devices, p_view);
    // The host of the physics and of the clock: the first robot, or the
    // devices of a cell without robot (a station of sensors).
    m_robot = m_robots.empty() ? m_devices.get() : m_robots.front().get();
    // Robot devices, props and bodies of the world file.
    build(p_view);
}

RoboticCell::~RoboticCell() = default;

// -----------------------------------------------------------------------------
void RoboticCell::connect()
{
    // A scenario logic may have plugged its own backend in its setup.
    bool const plugged = std::ranges::any_of(
        m_robots,
        [](std::unique_ptr<RobotRuntime> const& p_robot) noexcept
        { return p_robot->getBackend() != nullptr; });
    if (!plugged)
    {
        connectBackend();
    }
    // Hold the home position, now with the backend.
    for (EntityDesc const* spec : robotsOf(m_desc))
    {
        requireRuntime(spec->id).hold(spec->home);
    }
    // The devices are fixed: reserve the memory of the cycle and start.
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->activate();
    }
    m_devices->activate();
}

// -----------------------------------------------------------------------------
void RoboticCell::build(SceneView* p_view)
{
    // Objects without physics; the rigid ones get their model with the backend.
    m_grasps.clear();
    m_grasps.push_back(std::make_unique<AbstractGrasp>());

    m_blind = true;
    for (EntityDesc const* robot_spec : robotsOf(m_desc))
    {
        RobotRuntime& robot = requireRuntime(robot_spec->id);
        EntityDesc const* tool = mountedTool(m_desc, robot_spec->id);
        buildDevices(robot, *robot_spec, tool, p_view);
    }
    EntityDesc cell;
    cell.id = CELL_DEVICES;
    cell.type = EntityDesc::Type::Robot;
    cell.sensors = m_desc.sensors;
    cell.actuators = m_desc.actuators;
    buildDevices(*m_devices, cell, nullptr, p_view);

    // --- Entities: one record each, in file order. ---------------------------
    m_frame = m_world.entity(WORLD_FRAME_ENTITY);
    m_frame.rotation(getScene(*m_robot).getUrdfFrame());
    m_records.reserve(m_desc.entities.size());
    for (EntityDesc const& spec : m_desc.entities)
    {
        if (spec.type == EntityDesc::Type::Tool && !spec.attach)
        {
            continue; // In storage.
        }
        Record& record = m_records.emplace_back();
        record.spec = &spec;
        buildRecord(record, p_view);
    }
}

// -----------------------------------------------------------------------------
void RoboticCell::buildDevices(RobotRuntime& p_robot,
                               EntityDesc const& p_spec,
                               EntityDesc const* p_tool,
                               SceneView* p_view)
{
    p_robot.setStartPose(p_spec.pose);
    // Robot frames of the attachments are taken at home.
    p_robot.hold(p_spec.home);
    // The world reader checked the names and the kinds against the model.
    JointSet& joints = p_robot.robot().getJoints();
    for (auto const& [name, rates] : p_spec.joint_rates.angles)
    {
        joints.setRateLimits(
            joints.requireRevolute(name), rates.acceleration, rates.jerk);
    }
    for (auto const& [name, rates] : p_spec.joint_rates.lengths)
    {
        joints.setRateLimits(
            joints.requirePrismatic(name), rates.acceleration, rates.jerk);
    }

    // --- Actuators: the robot's, then those of the mounted tool. ------------
    std::vector<ActuatorDesc> specs = p_spec.actuators;
    if (p_tool != nullptr)
    {
        specs.insert(
            specs.end(), p_tool->actuators.begin(), p_tool->actuators.end());
    }
    for (ActuatorDesc const& actuator : specs)
    {
        switch (actuator.type)
        {
            case ActuatorDesc::Type::JointGroup:
                p_robot.addActuator<JointGroup>(actuator.name, actuator.joints);
                break;
            case ActuatorDesc::Type::Motor:
                p_robot.addActuator<Motor>(actuator.name,
                                           actuator.joints.front());
                break;
            case ActuatorDesc::Type::Vacuum:
                p_robot.addActuator<VacuumGripper>(
                    actuator.name, actuator.link, actuator.length);
                break;
            case ActuatorDesc::Type::Speaker:
                p_robot.addActuator<Speaker>(actuator.name);
                break;
        }
    }

    // --- Sensors: cameras get a render source in the simulator. -------------
    std::vector<SensorDesc> sensors = p_spec.sensors;
    if (p_tool != nullptr)
    {
        sensors.insert(
            sensors.end(), p_tool->sensors.begin(), p_tool->sensors.end());
    }
    RobotScene const& scene = getScene(p_robot);
    auto requireFrame =
        [&scene](SensorDesc const& p_sensor, std::string const& p_frame)
    {
        if (!p_frame.empty() && !scene.getLink(p_frame))
        {
            throw std::runtime_error("Sensor '" + p_sensor.name +
                                     "': unknown link '" + p_frame + "'");
        }
    };
    for (SensorDesc const& spec : sensors)
    {
        switch (spec.type)
        {
            case SensorDesc::Type::Imu:
                requireFrame(spec, spec.imu.parent);
                p_robot.addSensor<Imu>(spec.name, spec.imu);
                continue;
            case SensorDesc::Type::Range:
                requireFrame(spec, spec.range.parent);
                p_robot.addSensor<RangeScanner>(spec.name, spec.range);
                continue;
            case SensorDesc::Type::ForceTorque:
                requireFrame(spec, spec.force_torque.link);
                p_robot.addSensor<ForceTorqueSensor>(spec.name,
                                                     spec.force_torque);
                continue;
            case SensorDesc::Type::Microphone:
                p_robot.addSensor<Microphone>(spec.name, spec.microphone);
                continue;
            case SensorDesc::Type::Camera:
                break;
        }
        requireFrame(spec, spec.camera.parent);
        Camera& camera = p_robot.addSensor<Camera>(spec.name, spec.camera);
        compages::world::Entity link =
            spec.camera.parent.empty() ? scene.getRoot()
                                       : scene.getLink(spec.camera.parent);
        if (p_view != nullptr)
        {
            camera.setSource(p_view->makeFrameSource(camera, link));
        }
        m_blind = m_blind && camera.getSource() == nullptr;
    }
}

// -----------------------------------------------------------------------------
void RoboticCell::buildRecord(Record& p_record, SceneView* p_view)
{
    EntityDesc const& spec = *p_record.spec;
    switch (spec.type)
    {
        case EntityDesc::Type::Robot:
        case EntityDesc::Type::Tool:
        {
            // Names of the physics backend: the robot prefix in a shared world.
            RobotRuntime const& owner = ownerOf(spec);
            std::string const prefix = prefixOf(owner.robot().getId());
            for (std::string const& link : readLinks(spec.model).names)
            {
                p_record.links.insert(prefix + link);
            }
            if (spec.type == EntityDesc::Type::Robot)
            {
                p_record.entity = getScene(owner).getRoot();
                p_record.nominal = spec.pose;
            }
            return;
        }
        case EntityDesc::Type::Prop:
        {
            ecs::Shape const object = shapeOf(spec);
            p_record.entity = m_world.entity(spec.id);
            p_record.entity.parent(m_frame).set(object);
            if (isRigidProp(m_desc, spec))
            {
                // A body of the physics backend: the abstract grasp leaves it
                // alone. A box moves (free body), a container does not (walls).
                p_record.entity.set(ecs::PhysicsBody{ spec.id });
                if (object.type == ecs::Shape::Type::BOX)
                {
                    p_record.body = spec.id;
                    p_record.links = { spec.id };
                }
                else
                {
                    p_record.links = { spec.id + "_floor",
                                       spec.id + "_wall_x0",
                                       spec.id + "_wall_x1",
                                       spec.id + "_wall_y0",
                                       spec.id + "_wall_y1" };
                }
            }
            if (p_view != nullptr)
            {
                p_view->drawObject(p_record.entity, object);
            }
            p_record.nominal = resolveNominal(spec);
            return;
        }
        case EntityDesc::Type::Actor:
        {
            // Kinematic: the story moves it. A box stands in when the view
            // has no model to draw, or headless.
            p_record.entity = m_world.entity(spec.id);
            p_record.entity.parent(m_frame);
            if (spec.shape)
            {
                ecs::Shape const object = shapeOf(spec);
                p_record.entity.set(object);
                if (p_view != nullptr && spec.model.empty())
                {
                    p_view->drawObject(p_record.entity, object);
                }
            }
            if (p_view != nullptr && !spec.model.empty())
            {
                p_view->drawActor(p_record.entity,
                                  spec.model,
                                  Radians(spec.actor.model_yaw),
                                  spec.actor.model_scale);
            }
            p_record.nominal = spec.pose;
            return;
        }
        case EntityDesc::Type::Body:
            break;
    }

    p_record.nominal = resolveNominal(spec);
    if (spec.shape)
    {
        p_record.body = spec.id;
        p_record.links = { spec.id };
        ecs::Shape const object = shapeOf(spec);
        p_record.entity = m_world.entity(spec.id);
        p_record.entity.parent(m_frame).set(object).set(
            ecs::PhysicsBody{ spec.id });
        if (p_view != nullptr)
        {
            p_view->drawObject(p_record.entity, object);
        }
        return;
    }
    // MuJoCo names of a model body start with its id: two copies of a
    // model can share the world. Another simulator names the whole model by
    // the id of its entity.
    UrdfLinks const links = readLinks(spec.model);
    std::string const prefix = spec.id + "/";
    p_record.body = m_desc.physics.backend == PhysicsSpec::Backend::External
                        ? spec.id
                        : prefix + links.root;
    for (std::string const& link : links.names)
    {
        p_record.links.insert(prefix + link);
    }
    p_record.frames = std::make_shared<Kinematics>(spec.model);
    if (p_view != nullptr)
    {
        p_record.entity = p_view->loadModel(m_world, spec.model);
    }
}
// -----------------------------------------------------------------------------
Pose RoboticCell::resolveNominal(EntityDesc const& p_spec) const
{
    if (!p_spec.attach)
    {
        return p_spec.pose;
    }
    Attachment const& attach = *p_spec.attach;
    EntityDesc const* parent = findEntity(m_desc, attach.parent);
    Pose base{ Vector3::ZERO, Quaternion{} };
    if (parent->type == EntityDesc::Type::Robot)
    {
        base = requireRobot(parent->id).requireWorldPose(attach.parent_frame);
    }
    else
    {
        Record const* record = this->record(parent->id);
        if (record == nullptr)
        {
            throw std::runtime_error("Entity '" + p_spec.id + "' hangs from '" +
                                     parent->id + "', declared after it");
        }
        base = record->nominal;
        if (!attach.parent_frame.empty())
        {
            if (record->frames == nullptr ||
                !record->frames->hasFrame(attach.parent_frame))
            {
                throw std::runtime_error("Entity '" + p_spec.id + "': '" +
                                         parent->id + "' has no frame '" +
                                         attach.parent_frame + "'");
            }
            base = base * record->frames->requireFramePose(attach.parent_frame);
        }
    }
    return base * attach.transform;
}
// -----------------------------------------------------------------------------
void RoboticCell::connectBackend()
{
    CellDesc const& world = m_desc;
    if (world.physics.backend == PhysicsSpec::Backend::External)
    {
        m_external = std::make_shared<ExternalWorld>();
        for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
        {
            robot->connect(
                ExternalWorld::member(m_external, robot->robot().getId()));
        }
        return;
    }
    MujocoOptions options = m_physics_options;
    // Rigid props rest on the ground: they need a floor.
    bool const rigid = std::ranges::any_of(
        world.entities,
        [this](EntityDesc const& p_entity)
        {
            return p_entity.type == EntityDesc::Type::Prop &&
                   isRigidProp(m_desc, p_entity);
        });
    options.floor = options.floor || world.floor || rigid;
    options.floor_friction = world.floor_friction;
    auto physics = std::make_shared<MujocoBackend>(options);
    // The first robot is the host chain; the others stand in the world with
    // a prefix of their own, their tool with the same prefix.
    if (m_robots.empty())
    {
        // No robot: the devices of the cell host the physics and the clock.
        (void)physics->loadRobot(cellModel(), ToolMount{}, ChainOptions{});
    }
    for (EntityDesc const* robot_spec : robotsOf(world))
    {
        std::string const prefix = prefixOf(robot_spec->id);
        ChainOptions chain;
        chain.pose = robot_spec->pose;
        chain.prefix = prefix;
        (void)physics->loadRobot(
            robot_spec->model, toolMountOf(world, robot_spec->id), chain);
    }
    for (Record const& record : m_records)
    {
        EntityDesc const& spec = *record.spec;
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
                         record.nominal,
                         spec.friction < 0.0 ? 1.0 : spec.friction });
        }
        else
        {
            ChainOptions chain{
                free, record.nominal, spec.friction, spec.id + "/"
            };
            (void)physics->load(spec.model, chain);
        }
    }
    addRigidProps(*physics);
    // One physics for the cell; each robot reaches it through its names.
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->connect(
            MujocoBackend::member(physics, prefixOf(robot->robot().getId())));
    }
    if (m_robots.empty())
    {
        m_devices->connect(MujocoBackend::member(physics, std::string()));
    }
}
// -----------------------------------------------------------------------------
void RoboticCell::addRigidProps(MujocoBackend& p_physics)
{
    std::vector<RigidGrasp::Graspable> graspable;
    for (Record const& record : m_records)
    {
        EntityDesc const& spec = *record.spec;
        if (spec.type != EntityDesc::Type::Prop || !isRigidProp(m_desc, spec))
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
                         record.nominal,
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
        Pose const& at = record.nominal;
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
        return;
    }
    // One weld per gripper and object; the object never collides with the
    // links of the tool that holds it (the tool of another robot, a drill,
    // still touches it).
    for (EntityDesc const& entity : m_desc.entities)
    {
        for (ActuatorDesc const& actuator : entity.actuators)
        {
            if (actuator.type != ActuatorDesc::Type::Vacuum)
            {
                continue;
            }
            RobotRuntime const& owner = ownerOf(entity);
            std::string const link =
                prefixOf(owner.robot().getId()) + (actuator.link.empty()
                                                       ? owner.robot().getTool()
                                                       : actuator.link);
            std::vector<std::string> tool_links;
            for (Record const& record : m_records)
            {
                if (record.spec->type == EntityDesc::Type::Tool &&
                    &ownerOf(*record.spec) == &owner)
                {
                    tool_links.insert(tool_links.end(),
                                      record.links.begin(),
                                      record.links.end());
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
    m_grasps.push_back(std::make_unique<RigidGrasp>(std::move(graspable)));
}
// -----------------------------------------------------------------------------
RobotScene const& RoboticCell::getScene(RobotRuntime const& p_runtime) const
{
    if (&p_runtime == m_devices.get())
    {
        return *m_devices_scene;
    }
    for (std::size_t i = 0; i < m_robots.size(); ++i)
    {
        if (m_robots[i].get() == &p_runtime)
        {
            return *m_scenes[i];
        }
    }
    throw std::logic_error("RoboticCell::getScene: robot '" +
                           p_runtime.robot().getId() + "' is not of this cell");
}

// -----------------------------------------------------------------------------
RobotScene& RoboticCell::getScene(RobotRuntime const& p_runtime)
{
    return const_cast<RobotScene&>(std::as_const(*this).getScene(p_runtime));
}

// -----------------------------------------------------------------------------
RobotRuntime const* RoboticCell::findRuntime(std::string_view p_id) const
{
    return const_cast<RoboticCell*>(this)->findRuntime(p_id);
}
// -----------------------------------------------------------------------------
RobotRuntime* RoboticCell::findRuntime(std::string_view p_id)
{
    for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
    {
        if (runtime->robot().getId() == p_id)
        {
            return runtime.get();
        }
    }
    return nullptr;
}
// -----------------------------------------------------------------------------
RobotRuntime const& RoboticCell::requireRuntime(std::string_view p_id) const
{
    return const_cast<RoboticCell*>(this)->requireRuntime(p_id);
}
// -----------------------------------------------------------------------------
RobotRuntime& RoboticCell::requireRuntime(std::string_view p_id)
{
    RobotRuntime* const found = findRuntime(p_id);
    if (found == nullptr)
    {
        throw std::invalid_argument("The cell has no robot '" +
                                    std::string(p_id) + "'");
    }
    return *found;
}
// -----------------------------------------------------------------------------
RobotRuntime const& RoboticCell::onlyRuntime() const
{
    if (m_robots.size() != 1U)
    {
        std::string ids;
        for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
        {
            ids += (ids.empty() ? "" : ", ") + runtime->robot().getId();
        }
        throw std::logic_error("The cell has " +
                               std::to_string(m_robots.size()) + " robots (" +
                               ids + "): name one with requireRobot(id)");
    }
    return *m_robot;
}
// -----------------------------------------------------------------------------
Robot const* RoboticCell::findRobot(std::string_view p_id) const
{
    RobotRuntime const* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}
// -----------------------------------------------------------------------------
Robot* RoboticCell::findRobot(std::string_view p_id)
{
    RobotRuntime* found = findRuntime(p_id);
    return found != nullptr ? &found->robot() : nullptr;
}
// -----------------------------------------------------------------------------
RobotRuntime const& RoboticCell::ownerOf(EntityDesc const& p_spec) const
{
    std::string_view const id =
        p_spec.type == EntityDesc::Type::Robot ? std::string_view(p_spec.id)
        : p_spec.type == EntityDesc::Type::Tool && p_spec.attach
            ? std::string_view(p_spec.attach->parent)
            : std::string_view();
    RobotRuntime const* const found = id.empty() ? nullptr : findRuntime(id);
    return found != nullptr ? *found : *m_robot;
}
// -----------------------------------------------------------------------------
std::string RoboticCell::prefixOf(std::string_view p_id) const
{
    return p_id == m_robot->robot().getId() ? std::string()
                                            : std::string(p_id) + "/";
}
// -----------------------------------------------------------------------------
void RoboticCell::syncClock()
{
    if (m_clock == &m_simulated_clock)
    {
        m_simulated_clock.set(m_robot->getTime());
    }
}
// -----------------------------------------------------------------------------
void RoboticCell::syncBodies()
{
    PhysicsWorld const* physics = m_robot->getPhysics();
    compages::Quatf const& up = getScene(*m_robot).getUrdfFrame();
    for (Record const& record : m_records)
    {
        if (record.body.empty() || !record.entity)
        {
            continue;
        }
        std::optional<Pose> const at =
            physics != nullptr ? physics->bodyPose(record.body) : std::nullopt;
        Pose const pose = at ? *at : record.nominal;
        compages::world::Entity entity = record.entity;
        if (record.spec->shape)
        {
            // Child of the Z-up frame: local pose is the world pose.
            entity.position(toFloat(pose.position))
                .rotation(toFloat(pose.rotation));
        }
        else
        {
            // Root of a loaded model, at the Compages root.
            entity.position(up * toFloat(pose.position))
                .rotation(up * toFloat(pose.rotation));
        }
    }
}
// -----------------------------------------------------------------------------
void RoboticCell::track()
{
    PhysicsWorld const* physics = m_robot->getPhysics();
    if (physics == nullptr)
    {
        return;
    }
    m_max_contacts = std::max(m_max_contacts, physics->contacts());
    std::vector<Contact> const contacts = physics->contactList();
    for (Record& record : m_records)
    {
        if (!record.links.empty())
        {
            record.peak_contacts =
                std::max(record.peak_contacts, contactsOf(record, contacts));
        }
    }
}
// -----------------------------------------------------------------------------
void RoboticCell::step(Seconds p_dt)
{
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument("RoboticCell::step: dt must be positive "
                                    "and finite");
    }
    // Every robot sends its commands, the physics of the cell (shared by
    // the robots, hosted by the first) advances once, every robot reads its
    // measures; then what the grippers hold.
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->secure();
        robot->write(p_dt);
    }
    m_devices->secure();
    m_devices->write(p_dt);
    if (PhysicsWorld* const physics = m_robot->getPhysics())
    {
        physics->advance(p_dt);
    }
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->read(p_dt);
    }
    m_devices->read(p_dt);
    syncClock();
    // One time for all: the entities take the bodies of this physics step
    // before the sensors, the grippers and the truth beliefs read them.
    syncBodies();
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->sense();
    }
    m_devices->sense();
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        for (std::unique_ptr<GraspModel> const& grasp : m_grasps)
        {
            grasp->update(*robot, m_world, *m_held);
        }
        bool through = m_prop_penetration.contains(robot->robot().getId());
        trackPropPenetration(*robot, m_world, *m_held, through);
        if (through)
        {
            m_prop_penetration.insert(robot->robot().getId());
        }
    }
    track();
}

// -----------------------------------------------------------------------------
void RoboticCell::reset(Seed p_seed)
{
    m_max_contacts = 0;
    m_prop_penetration.clear();

    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        ActuatorSet& actuators = robot->robot().getActuators();
        for (std::size_t i = 0; i < actuators.countDevices(); ++i)
        {
            if (auto* vacuum = dynamic_cast<VacuumGripper*>(&actuators[i]))
            {
                vacuum->setSuction(false);
                m_held->drop(*robot, *vacuum);
            }
        }
    }

    std::vector<RobotRuntime*> seeded;
    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        seeded.push_back(robot.get());
    }
    seeded.push_back(m_devices.get());
    for (RobotRuntime* robot : seeded)
    {
        SensorSet& sensors = robot->getSensors();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            if (auto* camera = dynamic_cast<Camera*>(&sensors[i]))
            {
                camera->setSeed(p_seed.derive(camera->getName()));
            }
            else if (auto* imu = dynamic_cast<Imu*>(&sensors[i]))
            {
                imu->setSeed(p_seed.derive(imu->getName()));
            }
            else if (auto* scanner = dynamic_cast<RangeScanner*>(&sensors[i]))
            {
                scanner->setSeed(p_seed.derive(scanner->getName()));
            }
            else if (auto* force =
                         dynamic_cast<ForceTorqueSensor*>(&sensors[i]))
            {
                force->setSeed(p_seed.derive(force->getName()));
            }
        }
    }

    for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
    {
        robot->reset();
    }
    m_devices->reset();
    // One time for the new episode: zero, then the time of the physics.
    m_clock->reset();
    syncClock();

    // Props and actors: where another simulator puts them, else where the
    // world file does, shifted per seed.
    Random random(p_seed.derive("world"));
    auto const placedOutside = [this](Record& p_record)
    {
        std::optional<Pose> const sent =
            m_external ? m_external->findPose(p_record.spec->id) : std::nullopt;
        if (sent)
        {
            p_record.entity.position(toFloat(sent->position))
                .rotation(toFloat(sent->rotation));
        }
        return sent.has_value();
    };
    for (Record& record : m_records)
    {
        record.peak_contacts = 0;
        EntityDesc const& spec = *record.spec;
        if (spec.type != EntityDesc::Type::Prop || placedOutside(record))
        {
            continue;
        }
        Vector3 at = record.nominal.position;
        at.x += random.uniform(spec.randomize[0][0], spec.randomize[0][1]);
        at.y += random.uniform(spec.randomize[1][0], spec.randomize[1][1]);
        at.z += random.uniform(spec.randomize[2][0], spec.randomize[2][1]);
        // A rigid box is a free body: the backend moves it, syncBodies copies.
        PhysicsWorld* physics = m_robot->getPhysics();
        if (record.body.empty() || physics == nullptr ||
            !physics->placeBody(record.body,
                                Pose{ at, record.nominal.rotation }))
        {
            record.entity.position(toFloat(at))
                .rotation(toFloat(record.nominal.rotation));
        }
    }
    for (Record& record : m_records)
    {
        EntityDesc const& spec = *record.spec;
        if (spec.type != EntityDesc::Type::Actor || placedOutside(record))
        {
            continue;
        }
        Vector3 at = record.nominal.position;
        at.x += random.uniform(spec.randomize[0][0], spec.randomize[0][1]);
        at.y += random.uniform(spec.randomize[1][0], spec.randomize[1][1]);
        at.z += random.uniform(spec.randomize[2][0], spec.randomize[2][1]);
        record.entity.position(toFloat(at))
            .rotation(toFloat(record.nominal.rotation));
    }
    syncBodies();
    m_world.update();
    for (Record& record : m_records)
    {
        record.initial = requirePose(record.spec->id);
    }
}

// -----------------------------------------------------------------------------
RoboticCell::Record const* RoboticCell::record(std::string_view p_id) const
{
    for (Record const& record : m_records)
    {
        if (record.spec->id == p_id)
        {
            return &record;
        }
    }
    return nullptr;
}
// -----------------------------------------------------------------------------
RoboticCell::Record const& RoboticCell::require(std::string_view p_id) const
{
    if (Record const* found = record(p_id))
    {
        return *found;
    }
    if (EntityDesc const* spec = findEntity(m_desc, p_id);
        spec != nullptr && spec->type == EntityDesc::Type::Tool)
    {
        throw std::invalid_argument("tool '" + std::string(p_id) +
                                    "' is not mounted");
    }
    std::vector<std::string_view> known;
    for (EntityDesc const& entity : m_desc.entities)
    {
        known.push_back(entity.id);
    }
    std::string const closest = closestWord(p_id, known);
    throw std::invalid_argument("unknown entity '" + std::string(p_id) + "'" +
                                (closest.empty()
                                     ? std::string{}
                                     : " (did you mean '" + closest + "'?)"));
}
// -----------------------------------------------------------------------------
compages::world::Entity RoboticCell::decorate(ecs::Shape const& p_object)
{
    compages::world::Entity entity = m_world.entity(p_object.name);
    entity.parent(m_frame).set(p_object).set(ecs::Decoration{});
    if (m_view != nullptr)
    {
        m_view->drawObject(entity, p_object);
    }
    return entity;
}
// -----------------------------------------------------------------------------
compages::world::Entity RoboticCell::entity(std::string_view p_id)
{
    Record const* found = record(p_id);
    return found != nullptr ? found->entity : compages::world::Entity{};
}
// -----------------------------------------------------------------------------
Pose RoboticCell::framePose(Record const& p_record,
                            std::string_view p_frame) const
{
    EntityDesc const& spec = *p_record.spec;
    std::string const frame(p_frame);
    switch (spec.type)
    {
        case EntityDesc::Type::Robot:
            return ownerOf(spec).requireTrueWorldPose(frame);
        case EntityDesc::Type::Tool:
            // A mounted tool is part of the robot chain; its tool_mount lands
            // on the flange (Pinocchio merges the two).
            return ownerOf(spec).requireTrueWorldPose(
                frame.empty() ? p_record.spec->attach->parent_frame : frame);
        case EntityDesc::Type::Prop:
        case EntityDesc::Type::Actor:
        {
            // Where it is now: a carried or pushed prop turns too, the story
            // moves an actor.
            auto const at = p_record.entity.position();
            auto const turn = p_record.entity.rotation();
            Pose const base{ Vector3(static_cast<double>(at.x),
                                     static_cast<double>(at.y),
                                     static_cast<double>(at.z)),
                             Quaternion(static_cast<double>(turn.w),
                                        static_cast<double>(turn.x),
                                        static_cast<double>(turn.y),
                                        static_cast<double>(turn.z)) };
            if (frame.empty())
            {
                return base;
            }
            auto const point = spec.actor.frames.find(frame);
            if (spec.type == EntityDesc::Type::Prop ||
                point == spec.actor.frames.end())
            {
                throw std::invalid_argument("'" + spec.id + "' has no frame '" +
                                            frame + "'");
            }
            return base * Pose{ point->second, Quaternion{} };
        }
        case EntityDesc::Type::Body:
            break;
    }
    PhysicsWorld const* physics = m_robot->getPhysics();
    std::optional<Pose> const root =
        physics != nullptr ? physics->bodyPose(p_record.body) : std::nullopt;
    Pose const base = root ? *root : p_record.nominal;
    if (frame.empty())
    {
        return base;
    }
    if (p_record.frames == nullptr || !p_record.frames->hasFrame(frame))
    {
        throw std::invalid_argument("'" + spec.id + "' has no frame '" + frame +
                                    "'");
    }
    return base * p_record.frames->requireFramePose(frame);
}
// -----------------------------------------------------------------------------
Pose RoboticCell::requirePose(std::string_view p_reference) const
{
    auto const [id, frame] = splitReference(p_reference);
    return framePose(require(id), frame);
}
// -----------------------------------------------------------------------------
Pose RoboticCell::requireDescribedPose(std::string_view p_reference) const
{
    auto const [id, frame] = splitReference(p_reference);
    Record const& record = require(id);
    switch (record.spec->type)
    {
        case EntityDesc::Type::Robot:
        case EntityDesc::Type::Tool:
            // The robot knows its own body.
            return framePose(record, frame);
        case EntityDesc::Type::Prop:
            if (!frame.empty())
            {
                throw std::invalid_argument("prop '" + record.spec->id +
                                            "' has no frame '" +
                                            std::string(frame) + "'");
            }
            return record.nominal;
        case EntityDesc::Type::Actor:
        {
            if (frame.empty())
            {
                return record.nominal;
            }
            auto const point = record.spec->actor.frames.find(frame);
            if (point == record.spec->actor.frames.end())
            {
                throw std::invalid_argument("'" + record.spec->id +
                                            "' has no frame '" +
                                            std::string(frame) + "'");
            }
            return record.nominal * Pose{ point->second, Quaternion{} };
        }
        case EntityDesc::Type::Body:
            break;
    }
    if (frame.empty())
    {
        return record.nominal;
    }
    std::string const link(frame);
    if (record.frames == nullptr || !record.frames->hasFrame(link))
    {
        throw std::invalid_argument("'" + record.spec->id + "' has no frame '" +
                                    link + "'");
    }
    return record.nominal * record.frames->requireFramePose(link);
}
// -----------------------------------------------------------------------------
//! Robot an entity belongs to: its own id for a robot, the robot it
//! is mounted on for a tool, empty otherwise.
static std::string_view assemblyOf(EntityDesc const& p_spec)
{
    if (p_spec.type == EntityDesc::Type::Robot)
    {
        return p_spec.id;
    }
    if (p_spec.type == EntityDesc::Type::Tool && p_spec.attach)
    {
        return p_spec.attach->parent;
    }
    return {};
}
// -----------------------------------------------------------------------------
int RoboticCell::contactsOf(Record const& p_record,
                            std::vector<Contact> const& p_contacts) const
{
    // A robot and its mounted tool are one assembly: a tool hitting the world
    // is a robot collision too, the robot touching its own tool is not.
    // Another robot, or its tool, is the world.
    std::string_view const assembly = assemblyOf(*p_record.spec);
    auto inAssembly = [&](std::string const& p_body)
    {
        return !assembly.empty() &&
               std::ranges::any_of(m_records,
                                   [&](Record const& p_peer)
                                   {
                                       return assemblyOf(*p_peer.spec) ==
                                                  assembly &&
                                              p_peer.links.contains(p_body);
                                   });
    };
    auto mine = [&](std::string const& p_body)
    {
        return p_record.links.contains(p_body) ||
               (p_record.spec->type == EntityDesc::Type::Robot &&
                inAssembly(p_body));
    };
    // A tool on the entities it works on (a drill on its workpiece).
    auto works =
        [&](std::string const& p_tool_body, std::string const& p_other_body)
    {
        auto const tool = std::ranges::find_if(
            m_records,
            [&](Record const& p_peer)
            {
                return p_peer.spec->type == EntityDesc::Type::Tool &&
                       p_peer.links.contains(p_tool_body);
            });
        return tool != m_records.end() &&
               std::ranges::any_of(tool->spec->touches,
                                   [&](std::string const& p_id)
                                   {
                                       Record const* workpiece = record(p_id);
                                       return workpiece != nullptr &&
                                              workpiece->links.contains(
                                                  p_other_body);
                                   });
    };
    int count = 0;
    for (Contact const& contact : p_contacts)
    {
        bool const first = mine(contact.first);
        bool const second = mine(contact.second);
        // Self contacts and the floor do not count.
        if (first == second || contact.first == Contact::GROUND ||
            contact.second == Contact::GROUND)
        {
            continue;
        }
        if (inAssembly(first ? contact.second : contact.first))
        {
            continue;
        }
        if (works(contact.first, contact.second) ||
            works(contact.second, contact.first))
        {
            continue;
        }
        ++count;
    }
    return count;
}
// -----------------------------------------------------------------------------
std::optional<double>
RoboticCell::requireQuery(std::string_view p_name,
                          std::vector<std::string> const& p_args) const
{
    for (ConditionQuery const& query : m_queries)
    {
        if (query.name != p_name)
        {
            continue;
        }
        if (p_args.size() < query.min_args || p_args.size() > query.max_args)
        {
            throw std::invalid_argument(
                "(" + query.name + " ...) takes " +
                std::to_string(query.min_args) +
                (query.min_args == query.max_args
                     ? ""
                     : " to " + std::to_string(query.max_args)) +
                " argument(s)");
        }
        return query.answer(p_args);
    }
    throw std::invalid_argument("unknown query '" + std::string(p_name) + "'");
}
// -----------------------------------------------------------------------------
void RoboticCell::addQuery(ConditionQuery p_query)
{
    for (ConditionQuery const& query : m_queries)
    {
        if (query.name == p_query.name)
        {
            throw std::invalid_argument("query '" + p_query.name +
                                        "' is declared twice");
        }
    }
    m_queries.push_back(std::move(p_query));
}
// -----------------------------------------------------------------------------
std::vector<ConditionQuery> RoboticCell::builtinQueries() const
{
    using Arguments = std::vector<std::string>;
    auto boolean = [](bool p_value) { return p_value ? 1.0 : 0.0; };
    std::vector<ConditionQuery> queries;

    auto error = [this](Arguments const& p_args,
                        bool p_angle) -> std::optional<double>
    {
        Record const& record = require(p_args[0]);
        Pose const now = framePose(record, {});
        if (!p_angle)
        {
            return norm(now.position - record.initial.position);
        }
        return angleBetween(now.rotation, record.initial.rotation);
    };
    queries.push_back({ "pose_error",
                        1U,
                        1U,
                        [error](Arguments const& p_args)
                        { return error(p_args, false); } });
    queries.push_back({ "orientation_error",
                        1U,
                        1U,
                        [error](Arguments const& p_args)
                        { return error(p_args, true); } });

    queries.push_back({ "distance",
                        2U,
                        2U,
                        [this](Arguments const& p_args) -> std::optional<double>
                        {
                            return norm(requirePose(p_args[0]).position -
                                        requirePose(p_args[1]).position);
                        } });

    queries.push_back(
        { "inside",
          2U,
          2U,
          [this, boolean](Arguments const& p_args) -> std::optional<double>
          {
              Record const& object = require(p_args[0]);
              Record const& container = require(p_args[1]);
              if (!object.spec->shape || !container.spec->shape)
              {
                  throw std::invalid_argument(
                      "(inside a b) compares two primitive shapes");
              }
              Vector3 const at = framePose(object, {}).position;
              Vector3 const center = framePose(container, {}).position;
              if (container.spec->shape->type == ShapeDesc::Type::Container)
              {
                  return boolean(scene::restsInside(shapeOf(*container.spec),
                                                    center,
                                                    at,
                                                    halfSize(*object.spec)));
              }
              Vector3 const half = halfSize(*container.spec);
              return boolean(std::abs(at.x - center.x) < half.x &&
                             std::abs(at.y - center.y) < half.y &&
                             std::abs(at.z - center.z) < half.z);
          } });

    auto contact = [this, boolean](Arguments const& p_args,
                                   bool p_on) -> std::optional<double>
    {
        std::string const name = p_on ? "on" : "touching";
        Record const& upper = require(p_args[0]);
        Record const& lower = require(p_args[1]);
        PhysicsWorld const* physics = m_robot->getPhysics();
        if (!upper.links.empty() && !lower.links.empty() && physics != nullptr)
        {
            // Bodies of the physics backend: a contact between them, below the
            // upper one for "on".
            double const height = framePose(upper, {}).position.z;
            for (Contact const& c : physics->contactList())
            {
                bool const between = (upper.links.contains(c.first) &&
                                      lower.links.contains(c.second)) ||
                                     (upper.links.contains(c.second) &&
                                      lower.links.contains(c.first));
                if (between && (!p_on || c.position.z < height))
                {
                    return 1.0;
                }
            }
            return 0.0;
        }
        if (!upper.spec->shape || !lower.spec->shape)
        {
            throw std::invalid_argument("(" + name +
                                        " a b) needs two bodies or two shapes");
        }
        // Props: the bottom face of the upper one on the top face of the
        // lower one, above its footprint.
        Vector3 const a = framePose(upper, {}).position;
        Vector3 const b = framePose(lower, {}).position;
        Vector3 const ha = halfSize(*upper.spec);
        Vector3 const hb = halfSize(*lower.spec);
        bool const stacked =
            std::abs((a.z - ha.z) - (b.z + hb.z)) < ON_TOLERANCE_M &&
            std::abs(a.x - b.x) < hb.x && std::abs(a.y - b.y) < hb.y;
        if (p_on)
        {
            return boolean(stacked);
        }
        return boolean(std::abs(a.x - b.x) <= ha.x + hb.x + ON_TOLERANCE_M &&
                       std::abs(a.y - b.y) <= ha.y + hb.y + ON_TOLERANCE_M &&
                       std::abs(a.z - b.z) <= ha.z + hb.z + ON_TOLERANCE_M);
    };
    queries.push_back({ "touching",
                        2U,
                        2U,
                        [contact](Arguments const& p_args)
                        { return contact(p_args, false); } });
    queries.push_back({ "on",
                        2U,
                        2U,
                        [contact](Arguments const& p_args)
                        { return contact(p_args, true); } });

    queries.push_back({ "collision_count",
                        1U,
                        1U,
                        [this](Arguments const& p_args) -> std::optional<double>
                        {
                            Record const& record = require(p_args[0]);
                            int count = record.peak_contacts;
                            if (record.spec->type == EntityDesc::Type::Robot &&
                                m_prop_penetration.contains(record.spec->id))
                            {
                                ++count;
                            }
                            return static_cast<double>(count);
                        } });

    queries.push_back(
        { "tool_is_attached",
          2U,
          2U,
          [this, boolean](Arguments const& p_args) -> std::optional<double>
          {
              EntityDesc const* tool = findEntity(m_desc, p_args[0]);
              if (tool == nullptr || tool->type != EntityDesc::Type::Tool)
              {
                  throw std::invalid_argument("'" + p_args[0] +
                                              "' is not a tool");
              }
              EntityDesc const* mounted =
                  tool->attach ? mountedTool(m_desc, tool->attach->parent)
                               : nullptr;
              bool const attached =
                  mounted == tool &&
                  p_args[1] == mounted->attach->parent + "." +
                                   mounted->attach->parent_frame;
              return boolean(attached);
          } });

    queries.push_back(
        { "joint_limits_respected",
          1U,
          1U,
          [this](Arguments const& p_args) -> std::optional<double>
          {
              EntityDesc const& spec = *require(p_args[0]).spec;
              if (spec.type != EntityDesc::Type::Robot)
              {
                  throw std::invalid_argument("'" + p_args[0] +
                                              "' is not a robot");
              }
              JointSet const& joints = ownerOf(spec).robot().getJoints();
              for (JointId id = 0; id < joints.countJoints(); ++id)
              {
                  double lower = 0.0;
                  double upper = 0.0;
                  if (joints.isPrismatic(id))
                  {
                      auto const limits =
                          joints.getLimits(joints.requirePrismatic(id));
                      lower = limits.lower.value();
                      upper = limits.upper.value();
                  }
                  else
                  {
                      auto const limits =
                          joints.getLimits(joints.requireRevolute(id));
                      lower = limits.lower.value();
                      upper = limits.upper.value();
                  }
                  double const at = joints.getPosition(id);
                  if (at < lower - JOINT_LIMIT_TOLERANCE ||
                      at > upper + JOINT_LIMIT_TOLERANCE)
                  {
                      return 0.0;
                  }
              }
              return 1.0;
          } });

    queries.push_back(
        { "holding",
          1U,
          2U,
          [this, boolean](Arguments const& p_args) -> std::optional<double>
          {
              // left.gripper, or gripper when one robot has it.
              ResourceId const resource = m_resources->find(p_args[0]);
              VacuumGripper const* gripper = nullptr;
              for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
              {
                  ActuatorSet const& actuators = robot->robot().getActuators();
                  for (std::size_t i = 0; i < actuators.countDevices(); ++i)
                  {
                      if (actuators.getResource(i) == resource)
                      {
                          gripper =
                              dynamic_cast<VacuumGripper const*>(&actuators[i]);
                      }
                  }
              }
              if (gripper == nullptr)
              {
                  throw std::invalid_argument(
                      "'" + p_args[0] +
                      "' is not a vacuum gripper (left.gripper, or gripper "
                      "when one robot has it)");
              }
              if (!gripper->isHolding())
              {
                  return 0.0;
              }
              if (p_args.size() == 1U)
              {
                  return 1.0;
              }
              compages::world::Entity const held =
                  m_world.entity(m_held->of(*gripper));
              return boolean(held.name() == p_args[1]);
          } });

    // Distance between the estimated and the true base of a robot (see
    // LocalizationFidelity).
    queries.push_back({ "base_error",
                        1U,
                        1U,
                        [this](Arguments const& p_args) -> std::optional<double>
                        {
                            RobotRuntime const* found = findRuntime(p_args[0]);
                            if (found == nullptr)
                            {
                                throw std::invalid_argument("'" + p_args[0] +
                                                            "' is not a robot");
                            }
                            return norm(found->robot().getBase().pose.position -
                                        found->getTrueBase().pose.position);
                        } });
    return queries;
}
} // namespace robotik
