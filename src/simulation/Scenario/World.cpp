// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/World.hpp"

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace robotik
{

// -----------------------------------------------------------------------------
//! A world error prefixed with the place it was found.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
//! Read sensor error settings as one standard deviation or a map of sigma,
//! bias, resolution and saturation: [min, max]. Sigma is the typical size of
//! the random error.
template <class Quantity>
static Result<NoiseModel<Quantity>> noise(ConfigNode const& p_node)
{
    NoiseModel<Quantity> model;
    if (p_node.isScalar() && p_node.asNumber())
    {
        model.sigma = Quantity(*p_node.asNumber());
    }
    else if (!p_node.isMap())
    {
        return failure("a noise is a number (sigma) or a map");
    }
    std::optional<std::array<double, 2>> bounds;
    ROBOTIK_TRY(p_node.read("noise",
                            { { "sigma", model.sigma },
                              { "bias", model.bias },
                              { "resolution", model.resolution },
                              { "saturation", bounds } }));
    if (bounds)
    {
        model.min = Quantity((*bounds)[0]);
        model.max = Quantity((*bounds)[1]);
    }
    if (model.sigma < Quantity(0.0) || model.resolution < Quantity(0.0))
    {
        return failure("noise: sigma and resolution must not be negative");
    }
    return model;
}

// -----------------------------------------------------------------------------
//! Reads an angle, in degrees in the file.
static Result<Radians> degrees(ConfigNode const& p_node)
{
    if (std::optional<double> const angle = p_node.asNumber())
    {
        return Radians(*angle * std::numbers::pi / 180.0);
    }
    return failure("an angle in degrees is expected, not '" + p_node.scalar() +
                   "'");
}

// -----------------------------------------------------------------------------
//! Reads @c [width, height] in pixels.
static Result<std::array<std::uint32_t, 2>> pixels(ConfigNode const& p_node)
{
    std::vector<ConfigNode> const& items = p_node.items();
    if (items.size() != 2U || !items[0].asNumber() || !items[1].asNumber())
    {
        return failure("resolution must be [width, height]");
    }
    return std::array{ static_cast<std::uint32_t>(*items[0].asNumber()),
                       static_cast<std::uint32_t>(*items[1].asNumber()) };
}

// -----------------------------------------------------------------------------
//! Reads a camera mount, its resolution and its clip planes.
static Result<void> readCamera(std::string const& p_where,
                               ConfigNode const& p_node,
                               CameraDesc& p_camera)
{
    std::array<std::uint32_t, 2> resolution{ 320U, 240U };
    Radians fov(70.0 * std::numbers::pi / 180.0);
    ROBOTIK_TRY(p_node.read(p_where,
                            { "type",
                              { "parent", p_camera.parent },
                              "position",
                              "rpy",
                              "quaternion",
                              { "resolution", resolution, pixels },
                              { "fov", fov, degrees },
                              { "frequency", p_camera.frequency },
                              { "noise", p_camera.noise } }));
    // Optical frame (z forward, x right, y down) in the parent link.
    ROBOTIK_TRY_ASSIGN(p_camera.mount, p_node.asPose());
    p_camera.intrinsics =
        CameraIntrinsics::fromFov(resolution[0], resolution[1], fov);
    return success();
}

// -----------------------------------------------------------------------------
//! Reads one sensor entry of an entity; errors name the sensor.
static Result<SensorDesc> readSensor(std::string const& p_where,
                                     std::string const& p_name,
                                     ConfigNode const& p_node)
{
    std::string const type = p_node.text("type");
    SensorDesc spec;
    spec.name = p_name;
    if (p_node.at("latency").asNumber().value_or(0.0) < 0.0)
    {
        return fail(p_where, "latency must not be negative");
    }

    // Each type has its own keys: a wrong key names the sensor and the key.
    if (type == "camera" || type == "rgbd")
    {
        // The pictures come with the step that draws them.
        if (p_node.has("latency"))
        {
            return fail(p_where, "cameras have no latency model");
        }
        spec.type = SensorDesc::Type::Camera;
        spec.camera.depth = type == "rgbd";
        ROBOTIK_TRY(readCamera(p_where, p_node, spec.camera));
    }
    else if (type == "imu")
    {
        spec.type = SensorDesc::Type::Imu;
        ROBOTIK_TRY(p_node.read(
            p_where,
            { "type",
              { "parent", spec.imu.parent },
              "position",
              "rpy",
              "quaternion",
              { "frequency", spec.imu.frequency },
              { "latency", spec.imu.latency },
              { "accelerometer",
                spec.imu.accelerometer,
                noise<LinearAcceleration> },
              { "gyroscope", spec.imu.gyroscope, noise<AngularVelocity> } }));
        ROBOTIK_TRY_ASSIGN(spec.imu.mount, p_node.asPose());
    }
    else if (type == "range")
    {
        spec.type = SensorDesc::Type::Range;
        RangeScannerDesc& range = spec.range;
        ROBOTIK_TRY(p_node.read(p_where,
                                { "type",
                                  { "parent", range.parent },
                                  "position",
                                  "rpy",
                                  "quaternion",
                                  { "beams", range.beams },
                                  { "fov", range.field_of_view, degrees },
                                  { "max_range", range.max_range },
                                  { "frequency", range.frequency },
                                  { "latency", range.latency },
                                  { "noise", range.noise, noise<Length> } }));
        ROBOTIK_TRY_ASSIGN(range.mount, p_node.asPose());
    }
    else if (type == "force_torque")
    {
        spec.type = SensorDesc::Type::ForceTorque;
        ForceTorqueDesc& force = spec.force_torque;
        ROBOTIK_TRY(p_node.read(p_where,
                                { "type",
                                  { "link", force.link },
                                  { "frequency", force.frequency },
                                  { "latency", force.latency },
                                  { "force", force.force, noise<Force> },
                                  { "torque", force.torque, noise<Torque> } }));
        if (force.link.empty())
        {
            return fail(p_where,
                        "a force/torque sensor needs the link it measures");
        }
    }
    else if (type == "microphone")
    {
        spec.type = SensorDesc::Type::Microphone;
        ROBOTIK_TRY(p_node.read(
            p_where, { "type", { "range", spec.microphone.range } }));
        if (spec.microphone.range <= Length(0.0))
        {
            return fail(p_where, "range must be positive");
        }
    }
    else
    {
        return fail(p_where,
                    "unknown type '" + type +
                        "' (camera, rgbd, imu, range, force_torque, "
                        "microphone)");
    }
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads one sensor entry of an entity.
static Result<SensorDesc> sensor(std::string const& p_where,
                                 std::string const& p_name,
                                 ConfigNode const& p_node)
{
    std::string const where = p_where + ", sensor '" + p_name + "'";
    return within(where, readSensor(where, p_name, p_node));
}

// -----------------------------------------------------------------------------
//! The sizes of a mobile base in the file, in m; zero: not given.
struct BaseSizes
{
    Length radius{ 0.0 };
    Length track{ 0.0 };
    Length axle{ 0.0 };
    Length half_length{ 0.0 };
    Length half_track{ 0.0 };
    Length distance{ 0.0 };
};

// -----------------------------------------------------------------------------
//! The wheel table of a mobile base, from its kind and its sizes.
static Result<WheelLayout> layoutOf(std::string const& p_kinematics,
                                    ConfigNode const& p_node,
                                    BaseSizes const& p_sizes)
{
    // The sizes that each kind needs, required and above zero.
    static std::map<std::string, std::vector<char const*>, std::less<>> const
        NEEDS{ { "differential", { "radius", "track" } },
               { "mecanum", { "radius", "half_length", "half_track" } },
               { "kiwi", { "radius", "distance" } } };
    auto const needs = NEEDS.find(p_kinematics);
    if (needs == NEEDS.end())
    {
        return failure("kinematics must be differential, mecanum or kiwi, "
                       "not '" +
                       p_kinematics + "'");
    }
    for (std::string const key : needs->second)
    {
        if (!p_node.has(key))
        {
            return failure(p_kinematics + " needs '" + key + "'");
        }
        double const size = p_node.at(key).asNumber().value_or(0.0);
        if (!std::isfinite(size) || size <= 0.0)
        {
            return failure("'" + key + "' must be above zero");
        }
    }
    if (p_kinematics == "differential")
    {
        return WheelLayout::differential(
            p_sizes.radius, p_sizes.track, p_sizes.axle);
    }
    if (p_kinematics == "mecanum")
    {
        return WheelLayout::mecanum(
            p_sizes.radius, p_sizes.half_length, p_sizes.half_track);
    }
    return WheelLayout::kiwi(p_sizes.radius, p_sizes.distance);
}

// -----------------------------------------------------------------------------
//! Reads the wheels and limits of a mobile base (type: mobile_base).
//! @param p_casters Receives the links that slide: a simulation needs them,
//!   the actuator does not.
static Result<ActuatorDesc::MobileBase>
mobileBase(std::string const& p_where,
           ConfigNode const& p_node,
           std::vector<std::string>& p_casters)
{
    std::vector<std::string> joints;
    std::string kinematics;
    BaseSizes sizes;
    std::vector<std::string> reversed;
    LinearVelocity speed(0.0);
    AngularVelocity turn(0.0);
    AngularVelocity wheel_speed(0.0);
    ROBOTIK_TRY(p_node.read(p_where,
                            { "type",
                              { "kinematics", kinematics },
                              { "joints", joints },
                              { "radius", sizes.radius },
                              { "track", sizes.track },
                              { "axle", sizes.axle },
                              { "half_length", sizes.half_length },
                              { "half_track", sizes.half_track },
                              { "distance", sizes.distance },
                              { "reversed", reversed },
                              { "casters", p_casters },
                              { "max_speed", speed },
                              { "max_turn", turn },
                              { "max_wheel_speed", wheel_speed } }));
    ROBOTIK_TRY_LET(layout,
                    within(p_where, layoutOf(kinematics, p_node, sizes)));
    std::size_t const count = layout.countWheels();
    if (joints.size() != count)
    {
        return fail(p_where,
                    kinematics + " needs " + std::to_string(count) +
                        " joints, in the order of the wheels, not " +
                        std::to_string(joints.size()));
    }
    // A joint whose axis points the other way: its wheel pushes backwards.
    std::vector<WheelLayout::Wheel> wheels;
    for (std::size_t i = 0; i < count; ++i)
    {
        wheels.push_back(layout.wheel(i));
    }
    for (std::string const& joint : reversed)
    {
        auto const found = std::ranges::find(joints, joint);
        if (found == joints.end())
        {
            return fail(p_where,
                        "reversed joint '" + joint + "' is not in joints");
        }
        auto& wheel = wheels[static_cast<std::size_t>(
            std::distance(joints.begin(), found))];
        wheel.forward = -wheel.forward;
        wheel.lateral = -wheel.lateral;
    }
    ROBOTIK_TRY_LET(turned, within(p_where, WheelLayout::create(wheels)));
    if (speed.value() < 0.0 || turn.value() < 0.0 || wheel_speed.value() < 0.0)
    {
        return fail(p_where,
                    "max_speed, max_turn and max_wheel_speed must "
                    "not be negative (0: no limit)");
    }
    return ActuatorDesc::MobileBase{ turned,
                                     std::move(joints),
                                     { speed, turn, wheel_speed } };
}

// -----------------------------------------------------------------------------
//! Reads one actuator entry of an entity.
static Result<ActuatorDesc> actuator(std::string const& p_where,
                                     std::string const& p_name,
                                     ConfigNode const& p_node,
                                     std::vector<std::string>& p_casters)
{
    std::string const where = p_where + ", actuator '" + p_name + "'";
    std::string const type = p_node.text("type");
    if (type == ActuatorDesc::JointGroup::WORD)
    {
        ActuatorDesc::JointGroup group;
        ROBOTIK_TRY(p_node.read(where, { "type", { "joints", group.joints } }));
        return ActuatorDesc{ p_name, group };
    }
    if (type == ActuatorDesc::Motor::WORD)
    {
        ActuatorDesc::Motor motor;
        ROBOTIK_TRY(p_node.read(where, { "type", { "joint", motor.joint } }));
        if (motor.joint.empty())
        {
            return fail(where, "a motor needs one joint");
        }
        return ActuatorDesc{ p_name, motor };
    }
    if (type == ActuatorDesc::Vacuum::WORD)
    {
        ActuatorDesc::Vacuum cup;
        ROBOTIK_TRY(p_node.read(
            where,
            { "type", { "parent", cup.link }, { "length", cup.length } }));
        return ActuatorDesc{ p_name, cup };
    }
    if (type == ActuatorDesc::Speaker::WORD)
    {
        ROBOTIK_TRY(p_node.read(where, { "type" }));
        return ActuatorDesc{ p_name, ActuatorDesc::Speaker{} };
    }
    if (type == ActuatorDesc::MobileBase::WORD)
    {
        ROBOTIK_TRY_LET(base, mobileBase(where, p_node, p_casters));
        return ActuatorDesc{ p_name, std::move(base) };
    }
    return fail(where,
                "unknown type '" + type +
                    "' (joint_group, motor, vacuum, speaker, mobile_base)");
}

// -----------------------------------------------------------------------------
//! Reads the devices of a robot, a tool or the cell.
static Result<void> readDevices(std::string const& p_where,
                                ConfigNode const& p_node,
                                std::vector<SensorDesc>& p_sensors,
                                std::vector<ActuatorDesc>& p_actuators,
                                std::vector<std::string>& p_casters)
{
    for (auto const& [name, node] : p_node.at("sensors").entries())
    {
        ROBOTIK_TRY_LET(spec, sensor(p_where, name, node));
        p_sensors.push_back(std::move(spec));
    }
    for (auto const& [name, node] : p_node.at("actuators").entries())
    {
        ROBOTIK_TRY_LET(spec, actuator(p_where, name, node, p_casters));
        p_actuators.push_back(std::move(spec));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads the names given to several devices. The members are checked when the
//! robot and its tool are built.
static Result<void> readGroups(std::string const& p_where,
                               ConfigNode const& p_node,
                               std::vector<ResourceGroup>& p_groups)
{
    for (auto const& [name, members] : p_node.at("groups").entries())
    {
        ResourceGroup group{ name, {} };
        for (ConfigNode const& member : members.items())
        {
            group.members.push_back(member.scalar());
        }
        if (group.members.empty())
        {
            return fail(p_where + ", group '" + name + "'",
                        "write its members: [left_arm, right_arm]");
        }
        p_groups.push_back(std::move(group));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads the @c actor: block of an entity of type actor.
static Result<ActorDesc> actorOf(std::string const& p_where,
                                 ConfigNode const& p_entity)
{
    ConfigNode const& node = p_entity.at("actor");
    ActorDesc spec;
    ROBOTIK_TRY(node.read(p_where + ", actor",
                          { { "height", spec.height },
                            { "radius", spec.radius },
                            { "walk_speed", spec.walk_speed },
                            { "run_speed", spec.run_speed },
                            { "turn_rate", spec.turn_rate },
                            { "turn_radius", spec.turn_radius },
                            { "model_yaw", spec.model_yaw },
                            { "model_scale", spec.model_scale },
                            { "fade", spec.fade },
                            { "clips", spec.clips },
                            "frames" }));
    ConfigNode const& frames = node.at("frames");
    for (auto const& [name, value] : frames.entries())
    {
        ROBOTIK_TRY_ASSIGN(spec.frames[name],
                           frames.vector3(name, Vector3::ZERO));
    }
    if (!spec.frames.contains("head"))
    {
        spec.frames["head"] = Vector3(0.0, 0.0, 0.93 * spec.height.value());
    }
    return spec;
}

// -----------------------------------------------------------------------------
//! Reads the shape block of an entity.
static Result<ShapeDesc> shape(std::string const& p_where,
                               ConfigNode const& p_entity)
{
    ShapeDesc spec;
    ConfigNode const& node = p_entity.at("shape");
    if (!node.has("type"))
    {
        return fail(p_where, "shape.type must be box or container");
    }
    ROBOTIK_TRY(node.read(p_where + ", shape",
                          { { "type",
                              spec.type,
                              { { "box", ShapeDesc::Type::Box },
                                { "container", ShapeDesc::Type::Container } } },
                            { "size", spec.size } }));
    ROBOTIK_TRY_LET(color, p_entity.vector3("color", Vector3(0.8, 0.8, 0.8)));
    spec.color = { static_cast<float>(color.x),
                   static_cast<float>(color.y),
                   static_cast<float>(color.z) };
    return spec;
}

// -----------------------------------------------------------------------------
//! "easel.canvas_mount" -> { "easel", "canvas_mount" }; "easel" -> { "easel",
//! "" }.
static std::pair<std::string, std::string> splitFrame(std::string const& p_text)
{
    std::size_t const dot = p_text.find('.');
    if (dot == std::string::npos)
    {
        return { p_text, {} };
    }
    return { p_text.substr(0, dot), p_text.substr(dot + 1U) };
}

// -----------------------------------------------------------------------------
//! True when a model reference is a file name, not a model id.
static bool isModelFile(std::string const& p_model)
{
    return p_model.find('/') != std::string::npos ||
           p_model.ends_with(".urdf") || p_model.ends_with(".glb") ||
           p_model.ends_with(".gltf");
}

// -----------------------------------------------------------------------------
//! Reads the @c joints: section of a robot: per joint, its largest
//! acceleration and jerk, in the unit of the joint (rad or m, per s², s³).
static Result<void> readJointRates(EntityDesc& p_spec,
                                   std::string const& p_where,
                                   ConfigNode const& p_joints)
{
    if (p_joints.entries().empty())
    {
        return success();
    }
    auto types = readJointTypes(p_spec.model);
    if (!types)
    {
        return fail(p_where, "joints: " + types.error());
    }
    for (auto const& [joint, node] : p_joints.entries())
    {
        std::string const where = p_where + ": joints." + joint;
        double acceleration = std::numeric_limits<double>::infinity();
        double jerk = acceleration;
        ROBOTIK_TRY(node.read(
            where, { { "acceleration", acceleration }, { "jerk", jerk } }));
        auto const found = types.value().find(joint);
        if (found == types.value().end())
        {
            return fail(where, "the model has no such moving joint");
        }
        if (!(acceleration > 0.0) || !(jerk > 0.0))
        {
            return fail(where, "acceleration and jerk must be positive");
        }
        if (found->second == JointType::Prismatic)
        {
            p_spec.joint_rates.lengths[joint] = {
                LinearAcceleration(acceleration), LinearJerk(jerk)
            };
        }
        else
        {
            p_spec.joint_rates.angles[joint] = {
                AngularAcceleration(acceleration), AngularJerk(jerk)
            };
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Finds the model of an entity, and prepares a URDF file once at load.
static Result<void> readModel(EntityDesc& p_spec,
                              std::filesystem::path const& p_directory,
                              AssetResolver const& p_assets)
{
    // A file name (not a model id) stays in the package.
    ROBOTIK_TRY_ASSIGN(p_spec.model,
                       isModelFile(p_spec.model_ref)
                           ? packageFile(p_directory, p_spec.model_ref)
                           : p_assets.resolveModel(p_spec.model_ref));
    p_spec.model_folder = p_spec.model.parent_path();
    p_spec.files.push_back(p_spec.model); // Before a copy takes its place.
    if (p_spec.model.extension() == ".urdf")
    {
        // A joint that the URDF reader of the kinematics would refuse is a
        // load error that names the joint.
        ROBOTIK_TRY(readJointTypes(p_spec.model));
        // Its meshes become absolute paths, found once here: the
        // physics, the kinematics and the view know no scheme.
        ROBOTIK_TRY_ASSIGN(p_spec.model,
                           p_assets.prepareModel(p_spec.model, p_directory));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c attach: the entity that carries this one, and where.
static Result<Attachment> readAttachment(ConfigNode const& p_node)
{
    Attachment attach;
    std::string parent;
    ROBOTIK_TRY(p_node.read("attach",
                            { { "parent", parent },
                              { "frame", attach.frame },
                              { "transform", attach.transform } }));
    std::tie(attach.parent, attach.parent_frame) = splitFrame(parent);
    if (attach.parent.empty())
    {
        return failure("attach.parent must name an entity (entity.frame)");
    }
    return attach;
}

// -----------------------------------------------------------------------------
//! Reads @c home: the rest value of each joint. The file gives plain
//! numbers. The robot model identifies which numbers are angles in radians and
//! which are lengths in metres.
static Result<void> readHome(EntityDesc& p_spec, ConfigNode const& p_home)
{
    if (p_home.entries().empty())
    {
        return success();
    }
    ROBOTIK_TRY_LET(types, within("home", readJointTypes(p_spec.model)));
    for (auto const& [joint, value] : p_home.entries())
    {
        std::optional<double> const position = value.asNumber();
        if (!position)
        {
            return failure("home." + joint + " is not a number");
        }
        auto const found = types.find(joint);
        if (found == types.end())
        {
            return failure("home." + joint +
                           ": the model has no such moving joint");
        }
        if (found->second == JointType::Prismatic)
        {
            p_spec.home.set(joint, Length(*position));
        }
        else
        {
            p_spec.home.set(joint, Radians(*position));
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c aliases: other names of the joints, for the generated C++.
static Result<void> readAliases(EntityDesc& p_spec, ConfigNode const& p_node)
{
    if (p_node.entries().empty())
    {
        return success();
    }
    ROBOTIK_TRY_LET(types, within("aliases", readJointTypes(p_spec.model)));
    for (auto const& [alias, joint] : p_node.entries())
    {
        if (!types.contains(joint.scalar()))
        {
            return failure("aliases." + alias +
                           ": the model has no moving joint '" +
                           joint.scalar() + "'");
        }
        p_spec.aliases[alias] = joint.scalar();
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads @c hardware: the motors, and what a real machine must have.
static Result<void> readHardware(EntityDesc& p_spec, ConfigNode const& p_node)
{
    if (p_node.entries().empty())
    {
        return success();
    }
    HardwareProfile& profile = p_spec.hardware;
    ROBOTIK_TRY(p_node.read(
        "hardware", { { "revision", profile.revision }, "require", "motors" }));
    for (ConfigNode const& need : p_node.at("require").items())
    {
        if (need.scalar() == "serial")
        {
            profile.needs_serial = true;
        }
        else if (need.scalar() == "calibration")
        {
            profile.needs_calibration = true;
        }
        else if (need.scalar() == "motors")
        {
            profile.needs_motors = true;
        }
        else
        {
            return failure("hardware.require: '" + need.scalar() +
                           "' is not serial, calibration nor motors");
        }
    }
    ROBOTIK_TRY_LET(types, within("hardware", readJointTypes(p_spec.model)));
    for (auto const& [joint, node] : p_node.at("motors").entries())
    {
        std::string const where = "hardware.motors." + joint;
        HardwareProfile::Motor motor;
        motor.joint = joint;
        std::optional<double> const id = node.at("id").asNumber();
        ROBOTIK_TRY(node.read(where,
                              { "id",
                                { "ratio", motor.ratio },
                                { "reversed", motor.reversed } }));
        if (!types.contains(joint))
        {
            return failure(where + ": the model has no such moving joint");
        }
        if (!id || *id != std::floor(*id) || *id < 0.0 || *id > 1e6)
        {
            return failure(where + ": give its number on the bus, id: 1");
        }
        motor.id = static_cast<int>(*id);
        profile.motors.push_back(std::move(motor));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads the fields of one entity; errors name the entity.
static Result<void> readEntity(EntityDesc& p_spec,
                               std::string const& p_where,
                               ConfigNode const& p_node,
                               std::filesystem::path const& p_directory,
                               AssetResolver const& p_assets)
{
    EntityDesc& spec = p_spec;
    std::string const& where = p_where;
    using Type = EntityDesc::Type;
    using Physics = EntityDesc::Physics;
    if (!p_node.has("type"))
    {
        return fail(where, "type must be robot, tool, body, prop or actor");
    }
    ROBOTIK_TRY(p_node.read(where,
                            { "id",
                              { "type",
                                spec.type,
                                { { "robot", Type::Robot },
                                  { "tool", Type::Tool },
                                  { "body", Type::Body },
                                  { "prop", Type::Prop },
                                  { "actor", Type::Actor } } },
                              { "kind", spec.kind },
                              { "model", spec.model_ref },
                              "shape",
                              "color",
                              { "pose", spec.pose },
                              { "attach", spec.attach, readAttachment },
                              { "physics",
                                spec.physics,
                                { { "none", Physics::None },
                                  { "fixed", Physics::Fixed },
                                  { "free", Physics::Free } } },
                              { "mass", spec.mass },
                              { "friction", spec.friction },
                              "randomize",
                              "home",
                              "joints",
                              "sensors",
                              "actuators",
                              "groups",
                              "aliases",
                              "hardware",
                              { "touches", spec.touches },
                              { "words", spec.words },
                              "actor" }));
    spec.kind = lowerCase(spec.kind);
    if (!spec.model_ref.empty())
    {
        ROBOTIK_TRY(readModel(spec, p_directory, p_assets));
    }
    if (p_node.has("color"))
    {
        ROBOTIK_TRY_LET(color, p_node.vector3("color", Vector3::ZERO));
        spec.color = { color.x, color.y, color.z };
    }
    if (p_node.has("shape"))
    {
        ROBOTIK_TRY_ASSIGN(spec.shape, shape(where, p_node));
    }
    if (spec.type == Type::Actor)
    {
        // A glTF model, a box, both (the box stands in when no view draws
        // it), or neither: a point that only the story moves.
        ROBOTIK_TRY_ASSIGN(spec.actor, actorOf(where, p_node));
    }
    else if (p_node.has("actor"))
    {
        return fail(where,
                    "only an entity of type actor has an 'actor:' block");
    }
    else if (spec.model.empty() == !spec.shape.has_value())
    {
        return fail(where, "give either a model or a shape");
    }
    ROBOTIK_TRY(p_node.at("randomize")
                    .read("randomize",
                          { { "x", spec.randomize[0] },
                            { "y", spec.randomize[1] },
                            { "z", spec.randomize[2] } }));
    ROBOTIK_TRY(readHome(spec, p_node.at("home")));
    ROBOTIK_TRY(readJointRates(spec, where, p_node.at("joints")));
    ROBOTIK_TRY(
        readDevices(where, p_node, spec.sensors, spec.actuators, spec.casters));
    if (p_node.has("groups") && spec.type != Type::Robot)
    {
        return fail(where, "'groups' is for a robot, or for the cell");
    }
    if ((p_node.has("aliases") || p_node.has("hardware")) &&
        spec.type != Type::Robot)
    {
        return fail(where, "'aliases' and 'hardware' are for a robot");
    }
    ROBOTIK_TRY(readAliases(spec, p_node.at("aliases")));
    ROBOTIK_TRY(readHardware(spec, p_node.at("hardware")));
    return readGroups(where, p_node, spec.groups);
}

// -----------------------------------------------------------------------------
//! The entry @p_key of a map, kept even when its value is null (a null value
//! removes a field of a robot file); null when the map has no such key.
static std::pair<std::string, ConfigNode> const*
entryOf(ConfigNode const& p_map, std::string_view p_key)
{
    auto const found = std::ranges::find(
        p_map.entries(), p_key, &std::pair<std::string, ConfigNode>::first);
    return found == p_map.entries().end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
//! @p_over written over @p_base: two maps merge key by key, a null value
//! removes the key, anything else (a value, a list) replaces.
static ConfigNode overlay(ConfigNode const& p_base, ConfigNode const& p_over)
{
    if (!p_base.isMap() || !p_over.isMap())
    {
        return p_over;
    }
    ConfigNode result;
    for (auto const& [key, value] : p_base.entries())
    {
        auto const* over = entryOf(p_over, key);
        if (over == nullptr)
        {
            result.put(key, value);
        }
        else if (!over->second.isNull())
        {
            result.put(key, overlay(value, over->second));
        }
    }
    for (auto const& [key, value] : p_over.entries())
    {
        if (entryOf(p_base, key) == nullptr && !value.isNull())
        {
            result.put(key, value);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
//! @p_node without the key @p_key.
static ConfigNode without(ConfigNode const& p_node, std::string_view p_key)
{
    ConfigNode result;
    for (auto const& [key, value] : p_node.entries())
    {
        if (key != p_key)
        {
            result.put(key, value);
        }
    }
    return result;
}

// -----------------------------------------------------------------------------
//! The robot @p_name of the robot file @p_file, with what its @c use: chain
//! gives: a robot of the same file (a name) or of a pack (an id). An empty
//! @p_name takes the only robot of the file. @p_chain holds the robots
//! being read, to refuse a loop. @p_files gets the files read.
static Result<ConfigNode>
expandRobot(std::filesystem::path const& p_file,
            std::string p_name,
            bool p_in_pack,
            AssetResolver const& p_assets,
            std::vector<std::string>& p_chain,
            std::vector<std::filesystem::path>& p_files)
{
    p_files.push_back(p_file);
    std::string const file_name = p_file.filename().string();
    ROBOTIK_TRY_LET(loaded, within(file_name, ConfigNode::load(p_file)));
    ConfigNode const& robots = loaded.at("robots");
    if (!robots.isMap())
    {
        return fail(file_name, "no 'robots:' section");
    }
    if (p_name.empty())
    {
        if (robots.entries().size() != 1U)
        {
            return fail(file_name,
                        "the file holds several robots: name one by its id "
                        "in a pack");
        }
        p_name = robots.entries().front().first;
    }
    std::string const where = file_name + ", robot '" + p_name + "'";
    ConfigNode const& robot = robots.at(p_name);
    if (!robot.isMap())
    {
        return fail(file_name, "no robot '" + p_name + "'");
    }
    std::string const key = p_file.string() + "#" + p_name;
    if (std::ranges::find(p_chain, key) != p_chain.end())
    {
        return fail(where, "its 'use:' comes back to itself");
    }
    std::string use;
    std::string model;
    ROBOTIK_TRY(robot.read(where,
                           { { "use", use },
                             { "model", model },
                             "home",
                             "joints",
                             "sensors",
                             "actuators",
                             "groups",
                             "aliases",
                             "hardware" }));
    if (use.empty() == model.empty())
    {
        return fail(where, "give either a model or a robot to 'use:'");
    }
    if (use.empty())
    {
        // A file name would be read from the package of the world, not
        // from the pack of the robot file.
        if (p_in_pack && isModelFile(model))
        {
            return fail(where,
                        "a robot file of a pack names its model by id "
                        "(<pack>.<model>), not by a file name");
        }
        return robot;
    }
    p_chain.push_back(key);
    ConfigNode base;
    if (use.find('.') == std::string::npos)
    {
        ROBOTIK_TRY_ASSIGN(
            base,
            expandRobot(p_file, use, p_in_pack, p_assets, p_chain, p_files));
    }
    else
    {
        ROBOTIK_TRY_LET(file, within(where, p_assets.resolveRobot(use)));
        ROBOTIK_TRY_ASSIGN(base,
                           expandRobot(file,
                                       use.substr(use.rfind('.') + 1U),
                                       true,
                                       p_assets,
                                       p_chain,
                                       p_files));
    }
    p_chain.pop_back();
    return overlay(base, without(robot, "use"));
}

// -----------------------------------------------------------------------------
//! The entity @p_node laid over the robot it names with @c use: (a robot
//! id of a pack, or the path of a robot file of the package that holds one
//! robot); @p_node itself when it names none. @p_files gets the files read.
static Result<ConfigNode>
withRobotFile(std::string const& p_where,
              ConfigNode const& p_node,
              std::filesystem::path const& p_directory,
              AssetResolver const& p_assets,
              std::vector<std::filesystem::path>& p_files)
{
    std::string const reference = p_node.text("use");
    if (reference.empty())
    {
        return p_node;
    }
    if (p_node.has("model"))
    {
        return fail(p_where, "the model comes from the robot of 'use:'");
    }
    std::string const type = p_node.text("type");
    if (!type.empty() && type != "robot")
    {
        return fail(p_where, "'use:' names a robot: the type is robot");
    }
    bool const path = reference.find('/') != std::string::npos ||
                      fileRole(reference) == FileRole::Robot;
    ROBOTIK_TRY_LET(file,
                    within(p_where,
                           path ? packageFile(p_directory, reference)
                                : p_assets.resolveRobot(reference)));
    std::string const name =
        path ? std::string() : reference.substr(reference.rfind('.') + 1U);
    std::vector<std::string> chain;
    ROBOTIK_TRY_LET(
        robot,
        within(p_where,
               expandRobot(file, name, !path, p_assets, chain, p_files)));
    ConfigNode merged = overlay(robot, without(p_node, "use"));
    if (type.empty())
    {
        merged.put("type", ConfigNode("robot"));
    }
    return merged;
}

// -----------------------------------------------------------------------------
//! Reads one entity, including its model, shape and devices.
static Result<EntityDesc> entity(std::string const& p_world,
                                 ConfigNode const& p_node,
                                 std::filesystem::path const& p_directory,
                                 AssetResolver const& p_assets)
{
    EntityDesc spec;
    spec.id = p_node.text("id");
    if (spec.id.empty() || spec.id.find('.') != std::string::npos)
    {
        return fail(p_world, "every entity needs an id without '.'");
    }
    std::string const where = p_world + ", entity '" + spec.id + "'";
    ROBOTIK_TRY_LET(
        node, withRobotFile(where, p_node, p_directory, p_assets, spec.files));
    ROBOTIK_TRY(
        within(where, readEntity(spec, where, node, p_directory, p_assets)));

    // A primitive body without a physics keyword falls freely.
    if (spec.type == EntityDesc::Type::Body &&
        spec.physics == EntityDesc::Physics::None)
    {
        spec.physics = EntityDesc::Physics::Free;
    }
    return spec;
}

// -----------------------------------------------------------------------------
Result<CellDesc> readWorld(ConfigNode const& p_world,
                           std::filesystem::path const& p_directory,
                           AssetResolver const& p_assets)
{
    CellDesc world;
    world.id = p_world.text("id");
    std::string const where = "world '" + world.id + "'";
    if (world.id.empty())
    {
        return fail("world", "an id is required");
    }
    ROBOTIK_TRY(p_world.read(where, { "id", "floor", "cell", "entities" }));
    ConfigNode const& floor = p_world.at("floor");
    if (floor.isMap())
    {
        world.floor = true;
        ROBOTIK_TRY(floor.read(where + ", floor",
                               { { "friction", world.floor_friction } }));
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(world.floor,
                           within(where, p_world.flag("floor", world.floor)));
    }
    // The devices fixed to the cell: a camera above the table.
    ConfigNode const& cell = p_world.at("cell");
    ROBOTIK_TRY(
        cell.read(where + ", cell", { "sensors", "actuators", "groups" }));
    std::vector<std::string> casters; // Nothing rolls there: see validate.
    ROBOTIK_TRY(readDevices(
        where + ", cell", cell, world.sensors, world.actuators, casters));
    ROBOTIK_TRY(readGroups(where + ", cell", cell, world.groups));
    // No entities: a cell of devices only (validate asks for one of them).
    ConfigNode const& entities = p_world.at("entities");
    if (!entities.isNull() && !entities.isSequence())
    {
        return fail(where, "entities must be a list");
    }
    ROBOTIK_TRY_ASSIGN(
        world.entities,
        readEach(entities,
                 [&](ConfigNode const& p_node)
                 { return entity(where, p_node, p_directory, p_assets); }));
    // The rules shared with a description written in C++.
    ROBOTIK_TRY(validate(world));
    return world;
}

// -----------------------------------------------------------------------------
Result<CellDesc> loadWorld(std::filesystem::path const& p_path,
                           AssetResolver const& p_assets)
{
    ROBOTIK_TRY_LET(world, ConfigNode::loadSection(p_path, "world"));
    ROBOTIK_TRY_LET(root, packageRoot(p_path));
    return readWorld(world, root, p_assets);
}

// -----------------------------------------------------------------------------
Result<CellDesc> parseWorld(std::string const& p_text)
{
    ROBOTIK_TRY_LET(text, ConfigNode::parse(p_text));

    // The physics is a key of a scenario: read it apart from the world.
    ConfigNode node;
    node.put("id", ConfigNode("world"));
    for (auto const& [key, value] : text.entries())
    {
        if (key != "physics")
        {
            node.put(key, value);
        }
    }
    ROBOTIK_TRY_LET(world, readWorld(node, ".", AssetResolver::standard()));
    ROBOTIK_TRY(readPhysics(world.physics, text.at("physics")));
    return world;
}

} // namespace robotik
