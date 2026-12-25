// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/World.hpp"

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Simulation/Scenario/FileRole.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"
#include "RobotIK/Robot/Joints.hpp"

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
//! @p_result, its error prefixed with @p_where unless it already names it.
template <typename T>
static Result<T> within(std::string const& p_where, Result<T> p_result)
{
    if (!p_result && !p_result.error().starts_with(p_where))
    {
        return fail(p_where, p_result.error());
    }
    return p_result;
}

// -----------------------------------------------------------------------------
//! Read sensor error settings as one standard deviation or a map of sigma,
//! bias, resolution and saturation: [min, max]. Sigma is the typical size of
//! the random error.
template <class Quantity>
static Result<NoiseModel<Quantity>> noise(ConfigNode const& p_node,
                                          std::string_view p_key)
{
    ConfigNode const& node = p_node.at(p_key);
    NoiseModel<Quantity> model;
    if (node.isNull())
    {
        return model;
    }
    if (node.isScalar())
    {
        ROBOTIK_TRY_ASSIGN(model.sigma, p_node.quantity(p_key, Quantity(0.0)));
        return model;
    }
    ROBOTIK_TRY(
        node.checkKeys({ "sigma", "bias", "resolution", "saturation" }, p_key));
    ROBOTIK_TRY_ASSIGN(model.sigma, node.quantity("sigma", Quantity(0.0)));
    ROBOTIK_TRY_ASSIGN(model.bias, node.quantity("bias", Quantity(0.0)));
    ROBOTIK_TRY_ASSIGN(model.resolution,
                       node.quantity("resolution", Quantity(0.0)));
    if (node.has("saturation"))
    {
        std::array<double, 2> bounds{};
        ROBOTIK_TRY_ASSIGN(bounds, node.range("saturation"));
        model.min = Quantity(bounds[0]);
        model.max = Quantity(bounds[1]);
    }
    if (model.sigma < Quantity(0.0) || model.resolution < Quantity(0.0))
    {
        return failure("'" + std::string(p_key) +
                       "': sigma and resolution must not be negative");
    }
    return model;
}

// -----------------------------------------------------------------------------
//! Reads a camera mount, its resolution and its clip planes.
static Result<CameraDesc>
cameraConfig(std::string const& p_where, ConfigNode const& p_node, bool p_depth)
{
    CameraDesc config;
    config.parent = p_node.text("parent");
    // Optical frame (z forward, x right, y down) in the parent link.
    ROBOTIK_TRY_ASSIGN(config.mount, p_node.asPose());
    ConfigNode const& resolution = p_node.at("resolution");
    double width = 320.0;
    double height = 240.0;
    if (!resolution.isNull())
    {
        if (!resolution.isSequence() || resolution.items().size() != 2U ||
            !resolution.items()[0].asNumber() ||
            !resolution.items()[1].asNumber())
        {
            return fail(p_where, "resolution must be [width, height]");
        }
        width = *resolution.items()[0].asNumber();
        height = *resolution.items()[1].asNumber();
    }
    double fov = 70.0;
    ROBOTIK_TRY_ASSIGN(fov, p_node.number("fov", fov));
    fov *= std::numbers::pi / 180.0;
    config.intrinsics =
        CameraIntrinsics::fromFov(static_cast<std::uint32_t>(width),
                                  static_cast<std::uint32_t>(height),
                                  Radians(fov));
    ROBOTIK_TRY_ASSIGN(config.frequency,
                       p_node.quantity("frequency", Frequency(30.0)));
    config.depth = p_depth;
    ROBOTIK_TRY_ASSIGN(config.noise, p_node.number("noise", 0.0));
    return config;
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
    double latency_s = 0.0;
    ROBOTIK_TRY_ASSIGN(latency_s, p_node.number("latency", 0.0));
    Seconds const latency(latency_s);
    if (latency.value() < 0.0)
    {
        return fail(p_where, "latency must not be negative");
    }
    if (type == "camera" || type == "rgbd")
    {
        if (p_node.has("latency"))
        {
            return fail(p_where, "cameras have no latency model");
        }
        ROBOTIK_TRY(p_node.checkKeys({ "type",
                                       "parent",
                                       "position",
                                       "rpy",
                                       "quaternion",
                                       "resolution",
                                       "fov",
                                       "frequency",
                                       "noise",
                                       "latency" },
                                     p_where));
        spec.type = SensorDesc::Type::Camera;
        ROBOTIK_TRY_ASSIGN(spec.camera,
                           cameraConfig(p_where, p_node, type == "rgbd"));
    }
    else if (type == "imu")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type",
                                       "parent",
                                       "position",
                                       "rpy",
                                       "quaternion",
                                       "frequency",
                                       "latency",
                                       "accelerometer",
                                       "gyroscope" },
                                     p_where));
        spec.type = SensorDesc::Type::Imu;
        spec.imu.parent = p_node.text("parent");
        ROBOTIK_TRY_ASSIGN(spec.imu.mount, p_node.asPose());
        ROBOTIK_TRY_ASSIGN(spec.imu.frequency,
                           p_node.quantity("frequency", spec.imu.frequency));
        spec.imu.latency = latency;
        ROBOTIK_TRY_ASSIGN(spec.imu.accelerometer,
                           noise<LinearAcceleration>(p_node, "accelerometer"));
        ROBOTIK_TRY_ASSIGN(spec.imu.gyroscope,
                           noise<AngularVelocity>(p_node, "gyroscope"));
    }
    else if (type == "range")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type",
                                       "parent",
                                       "position",
                                       "rpy",
                                       "quaternion",
                                       "beams",
                                       "fov",
                                       "max_range",
                                       "frequency",
                                       "latency",
                                       "noise" },
                                     p_where));
        spec.type = SensorDesc::Type::Range;
        RangeScannerDesc& range = spec.range;
        range.parent = p_node.text("parent");
        ROBOTIK_TRY_ASSIGN(range.mount, p_node.asPose());
        double beams = 0.0;
        ROBOTIK_TRY_ASSIGN(beams, p_node.number("beams", range.beams));
        range.beams = static_cast<std::uint32_t>(beams);
        double fov = 360.0;
        ROBOTIK_TRY_ASSIGN(fov, p_node.number("fov", fov));
        range.field_of_view = Radians(fov * std::numbers::pi / 180.0);
        double max_range = range.max_range.value();
        ROBOTIK_TRY_ASSIGN(max_range, p_node.number("max_range", max_range));
        range.max_range = Length(max_range);
        ROBOTIK_TRY_ASSIGN(range.frequency,
                           p_node.quantity("frequency", range.frequency));
        range.latency = latency;
        ROBOTIK_TRY_ASSIGN(range.noise, noise<Length>(p_node, "noise"));
    }
    else if (type == "force_torque")
    {
        ROBOTIK_TRY(p_node.checkKeys(
            { "type", "link", "frequency", "latency", "force", "torque" },
            p_where));
        spec.type = SensorDesc::Type::ForceTorque;
        ForceTorqueDesc& force = spec.force_torque;
        force.link = p_node.text("link");
        if (force.link.empty())
        {
            return fail(p_where,
                        "a force/torque sensor needs the link it measures");
        }
        ROBOTIK_TRY_ASSIGN(force.frequency,
                           p_node.quantity("frequency", force.frequency));
        force.latency = latency;
        ROBOTIK_TRY_ASSIGN(force.force, noise<Force>(p_node, "force"));
        ROBOTIK_TRY_ASSIGN(force.torque, noise<Torque>(p_node, "torque"));
    }
    else if (type == "microphone")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type", "range" }, p_where));
        spec.type = SensorDesc::Type::Microphone;
        double range = spec.microphone.range.value();
        ROBOTIK_TRY_ASSIGN(range, p_node.number("range", range));
        if (range <= 0.0)
        {
            return fail(p_where, "range must be positive");
        }
        spec.microphone.range = Length(range);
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
//! Reads a size of a mobile base: required and above zero.
static Result<Length> size(std::string const& p_where,
                           ConfigNode const& p_node,
                           std::string const& p_kinematics,
                           std::string_view p_key)
{
    if (!p_node.has(p_key))
    {
        return fail(p_where,
                    p_kinematics + " needs '" + std::string(p_key) + "'");
    }
    ROBOTIK_TRY_LET(value, within(p_where, p_node.number(p_key, 0.0)));
    if (!std::isfinite(value) || value <= 0.0)
    {
        return fail(p_where, "'" + std::string(p_key) + "' must be above zero");
    }
    return Length(value);
}

// -----------------------------------------------------------------------------
//! Reads the wheels and limits of a mobile base (type: mobile_base).
static Result<void> readMobileBase(std::string const& p_where,
                                   ConfigNode const& p_node,
                                   ActuatorDesc& p_spec)
{
    ROBOTIK_TRY(p_node.checkKeys({ "type",
                                   "kinematics",
                                   "joints",
                                   "radius",
                                   "track",
                                   "axle",
                                   "half_length",
                                   "half_track",
                                   "distance",
                                   "reversed",
                                   "casters",
                                   "max_speed",
                                   "max_turn",
                                   "max_wheel_speed" },
                                 p_where));
    p_spec.type = ActuatorDesc::Type::MobileBase;
    p_spec.joints = p_node.strings("joints");
    p_spec.casters = p_node.strings("casters");
    std::string const kinematics = p_node.text("kinematics");
    ROBOTIK_TRY_LET(radius, size(p_where, p_node, kinematics, "radius"));
    Result<WheelLayout> layout = failure("");
    if (kinematics == "differential")
    {
        ROBOTIK_TRY_LET(track, size(p_where, p_node, kinematics, "track"));
        ROBOTIK_TRY_LET(axle, within(p_where, p_node.number("axle", 0.0)));
        layout = WheelLayout::differential(radius, track, Length(axle));
    }
    else if (kinematics == "mecanum")
    {
        ROBOTIK_TRY_LET(length,
                        size(p_where, p_node, kinematics, "half_length"));
        ROBOTIK_TRY_LET(track, size(p_where, p_node, kinematics, "half_track"));
        layout = WheelLayout::mecanum(radius, length, track);
    }
    else if (kinematics == "kiwi")
    {
        ROBOTIK_TRY_LET(distance,
                        size(p_where, p_node, kinematics, "distance"));
        layout = WheelLayout::kiwi(radius, distance);
    }
    else
    {
        return fail(p_where,
                    "kinematics must be differential, mecanum or kiwi, not '" +
                        kinematics + "'");
    }
    if (!layout)
    {
        return fail(p_where, layout.error());
    }
    std::size_t const count = layout.value().countWheels();
    if (p_spec.joints.size() != count)
    {
        return fail(p_where,
                    kinematics + " needs " + std::to_string(count) +
                        " joints, in the order of the wheels, not " +
                        std::to_string(p_spec.joints.size()));
    }
    // A joint whose axis points the other way: its wheel pushes backwards.
    std::vector<WheelLayout::Wheel> wheels;
    for (std::size_t i = 0; i < count; ++i)
    {
        wheels.push_back(layout.value().getWheel(i));
    }
    for (std::string const& joint : p_node.strings("reversed"))
    {
        auto const found = std::ranges::find(p_spec.joints, joint);
        if (found == p_spec.joints.end())
        {
            return fail(p_where,
                        "reversed joint '" + joint + "' is not in joints");
        }
        auto& wheel = wheels[static_cast<std::size_t>(
            std::distance(p_spec.joints.begin(), found))];
        wheel.forward = -wheel.forward;
        wheel.lateral = -wheel.lateral;
    }
    ROBOTIK_TRY_LET(wheel_layout, within(p_where, WheelLayout::create(wheels)));
    p_spec.wheels = wheel_layout;
    ROBOTIK_TRY_LET(speed, within(p_where, p_node.number("max_speed", 0.0)));
    ROBOTIK_TRY_LET(turn, within(p_where, p_node.number("max_turn", 0.0)));
    ROBOTIK_TRY_LET(wheel,
                    within(p_where, p_node.number("max_wheel_speed", 0.0)));
    if (speed < 0.0 || turn < 0.0 || wheel < 0.0)
    {
        return fail(p_where,
                    "max_speed, max_turn and max_wheel_speed must "
                    "not be negative (0: no limit)");
    }
    p_spec.limits = { LinearVelocity(speed),
                      AngularVelocity(turn),
                      AngularVelocity(wheel) };
    return {};
}

// -----------------------------------------------------------------------------
//! Reads one actuator entry of an entity.
static Result<ActuatorDesc> actuator(std::string const& p_where,
                                     std::string const& p_name,
                                     ConfigNode const& p_node)
{
    std::string const where = p_where + ", actuator '" + p_name + "'";
    ActuatorDesc spec;
    spec.name = p_name;
    std::string const type = p_node.text("type");
    if (type == "joint_group")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type", "joints" }, where));
        spec.type = ActuatorDesc::Type::JointGroup;
        spec.joints = p_node.strings("joints");
    }
    else if (type == "motor")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type", "joint" }, where));
        spec.type = ActuatorDesc::Type::Motor;
        spec.joints = p_node.strings("joint");
        if (spec.joints.size() != 1U)
        {
            return fail(where, "a motor needs one joint");
        }
    }
    else if (type == "vacuum")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type", "parent", "length" }, where));
        spec.type = ActuatorDesc::Type::Vacuum;
        spec.link = p_node.text("parent");
        double length = 0.0;
        ROBOTIK_TRY_ASSIGN(length, within(where, p_node.number("length", 0.0)));
        spec.length = Length(length);
    }
    else if (type == "speaker")
    {
        ROBOTIK_TRY(p_node.checkKeys({ "type" }, where));
        spec.type = ActuatorDesc::Type::Speaker;
    }
    else if (type == "mobile_base")
    {
        ROBOTIK_TRY(readMobileBase(where, p_node, spec));
    }
    else
    {
        return fail(where,
                    "unknown type '" + type +
                        "' (joint_group, motor, vacuum, speaker, mobile_base)");
    }
    return spec;
}

// -----------------------------------------------------------------------------
//! Maps the type text of an entity onto its enum.
static Result<EntityDesc::Type> entityType(std::string const& p_where,
                                           std::string const& p_text)
{
    if (p_text == "robot")
        return EntityDesc::Type::Robot;
    if (p_text == "tool")
        return EntityDesc::Type::Tool;
    if (p_text == "body")
        return EntityDesc::Type::Body;
    if (p_text == "prop")
        return EntityDesc::Type::Prop;
    if (p_text == "actor")
        return EntityDesc::Type::Actor;
    return fail(p_where,
                "type must be robot, tool, body, prop or actor, not '" +
                    p_text + "'");
}

// -----------------------------------------------------------------------------
//! Reads the @c actor: block of an entity of type actor.
static Result<ActorDesc> actorOf(std::string const& p_where,
                                 ConfigNode const& p_entity)
{
    ConfigNode const& node = p_entity.at("actor");
    std::string const where = p_where + ", actor";
    ROBOTIK_TRY(node.checkKeys({ "height",
                                 "radius",
                                 "walk_speed",
                                 "run_speed",
                                 "turn_rate",
                                 "turn_radius",
                                 "model_yaw",
                                 "model_scale",
                                 "fade",
                                 "clips",
                                 "frames" },
                               where));
    ActorDesc spec;
    ROBOTIK_TRY_ASSIGN(spec.height, node.quantity("height", spec.height));
    ROBOTIK_TRY_ASSIGN(spec.radius, node.quantity("radius", spec.radius));
    ROBOTIK_TRY_ASSIGN(spec.walk_speed,
                       node.quantity("walk_speed", spec.walk_speed));
    ROBOTIK_TRY_ASSIGN(spec.run_speed,
                       node.quantity("run_speed", spec.run_speed));
    ROBOTIK_TRY_ASSIGN(spec.turn_rate,
                       node.quantity("turn_rate", spec.turn_rate));
    ROBOTIK_TRY_ASSIGN(spec.turn_radius,
                       node.quantity("turn_radius", spec.turn_radius));
    ROBOTIK_TRY_ASSIGN(spec.model_yaw,
                       node.quantity("model_yaw", spec.model_yaw));
    ROBOTIK_TRY_ASSIGN(spec.model_scale,
                       node.number("model_scale", spec.model_scale));
    ROBOTIK_TRY_ASSIGN(spec.fade, node.quantity("fade", spec.fade));
    for (auto const& [role, clip] : node.at("clips").entries())
    {
        if (!clip.isScalar())
        {
            return fail(where,
                        "clips." + role +
                            " must be the name of a clip of the model");
        }
        spec.clips[role] = clip.scalar();
    }
    ConfigNode const& frames = node.at("frames");
    for (auto const& [name, value] : frames.entries())
    {
        Vector3 point;
        ROBOTIK_TRY_ASSIGN(point, frames.vector3(name, Vector3::ZERO));
        spec.frames[name] = point;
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
    ConfigNode const& node = p_entity.at("shape");
    ROBOTIK_TRY(node.checkKeys({ "type", "size" }, p_where + ", shape"));
    ShapeDesc spec;
    std::string const type = node.text("type");
    if (type == "box")
    {
        spec.type = ShapeDesc::Type::Box;
    }
    else if (type == "container")
    {
        spec.type = ShapeDesc::Type::Container;
    }
    else
    {
        return fail(p_where,
                    "shape.type must be box or container, not '" + type + "'");
    }
    ROBOTIK_TRY_ASSIGN(spec.size, node.vector3("size", spec.size));
    Vector3 color{ 0.8, 0.8, 0.8 };
    ROBOTIK_TRY_ASSIGN(color, p_entity.vector3("color", color));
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
        ROBOTIK_TRY(node.checkKeys({ "acceleration", "jerk" }, where));
        auto const found = types.value().find(joint);
        if (found == types.value().end())
        {
            return fail(where, "the model has no such moving joint");
        }
        double const none = std::numeric_limits<double>::infinity();
        double acceleration = none;
        double jerk = none;
        ROBOTIK_TRY_ASSIGN(acceleration, node.number("acceleration", none));
        ROBOTIK_TRY_ASSIGN(jerk, node.number("jerk", none));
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
//! Reads the fields of one entity; errors name the entity.
static Result<void> readEntity(EntityDesc& p_spec,
                               std::string const& p_where,
                               ConfigNode const& p_node,
                               std::filesystem::path const& p_directory,
                               AssetResolver const& p_assets)
{
    EntityDesc& spec = p_spec;
    std::string const& where = p_where;
    ROBOTIK_TRY(p_node.checkKeys({ "id",
                                   "type",
                                   "kind",
                                   "model",
                                   "shape",
                                   "color",
                                   "pose",
                                   "attach",
                                   "physics",
                                   "mass",
                                   "friction",
                                   "randomize",
                                   "home",
                                   "joints",
                                   "sensors",
                                   "actuators",
                                   "touches",
                                   "words",
                                   "actor" },
                                 where));
    ROBOTIK_TRY_ASSIGN(spec.type, entityType(where, p_node.text("type")));
    spec.kind = lowerCase(p_node.text("kind"));
    spec.words = p_node.strings("words");
    spec.model_ref = p_node.text("model");
    if (!spec.model_ref.empty())
    {
        // A file name (not a model id) stays in the package.
        if (isModelFile(spec.model_ref))
        {
            ROBOTIK_TRY_ASSIGN(spec.model,
                               packageFile(p_directory, spec.model_ref));
        }
        else
        {
            ROBOTIK_TRY_ASSIGN(spec.model,
                               p_assets.resolveModel(spec.model_ref));
        }
        spec.model_folder = spec.model.parent_path();
        // Read a URDF file once at load: a joint that the URDF reader of the
        // kinematics would refuse is a load error that names the joint.
        if (spec.model.extension() == ".urdf")
        {
            auto const types = readJointTypes(spec.model);
            if (!types)
            {
                return fail(where, types.error());
            }
            // Its meshes become absolute paths, found once here: the
            // physics, the kinematics and the view know no scheme.
            auto prepared = p_assets.prepareModel(spec.model, p_directory);
            if (!prepared)
            {
                return fail(where, prepared.error());
            }
            spec.model = prepared.take();
        }
    }
    if (p_node.has("shape"))
    {
        ROBOTIK_TRY_ASSIGN(spec.shape, shape(where, p_node));
    }
    if (spec.type == EntityDesc::Type::Actor)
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
    ROBOTIK_TRY_ASSIGN(spec.pose, p_node.pose("pose"));
    if (p_node.has("attach"))
    {
        ConfigNode const& node = p_node.at("attach");
        ROBOTIK_TRY(
            node.checkKeys({ "parent", "frame", "transform" }, "attach"));
        Attachment attach;
        std::tie(attach.parent, attach.parent_frame) =
            splitFrame(node.text("parent"));
        attach.frame = node.text("frame");
        ROBOTIK_TRY_ASSIGN(attach.transform, node.pose("transform"));
        if (attach.parent.empty())
        {
            return fail(where,
                        "attach.parent must name an entity (entity.frame)");
        }
        spec.attach = std::move(attach);
    }
    std::string const physics = p_node.text("physics");
    if (physics == "free")
    {
        spec.physics = EntityDesc::Physics::Free;
    }
    else if (physics == "fixed")
    {
        spec.physics = EntityDesc::Physics::Fixed;
    }
    else if (!physics.empty() && physics != "none")
    {
        return fail(where, "physics must be none, fixed or free");
    }
    ROBOTIK_TRY_ASSIGN(spec.mass, p_node.quantity("mass", spec.mass));
    ROBOTIK_TRY_ASSIGN(spec.friction, p_node.number("friction", spec.friction));
    ConfigNode const& randomize = p_node.at("randomize");
    ROBOTIK_TRY(randomize.checkKeys({ "x", "y", "z" }, "randomize"));
    for (std::size_t axis = 0; axis < 3U; ++axis)
    {
        static constexpr std::array<char const*, 3> AXES = { "x", "y", "z" };
        ROBOTIK_TRY_ASSIGN(spec.randomize[axis], randomize.range(AXES[axis]));
    }

    ConfigNode const& home = p_node.at("home");
    if (!home.entries().empty())
    {
        // The file gives plain numbers. The robot model identifies which
        // numbers are angles in radians and which are lengths in metres.
        auto types = readJointTypes(spec.model);
        if (!types)
        {
            return fail(where, "home: " + types.error());
        }
        for (auto const& [joint, value] : home.entries())
        {
            std::optional<double> const position = value.asNumber();
            if (!position)
            {
                return fail(where, "home." + joint + " is not a number");
            }
            auto const found = types.value().find(joint);
            if (found == types.value().end())
            {
                return fail(where,
                            "home." + joint +
                                ": the model has no such "
                                "moving joint");
            }
            if (found->second == JointType::Prismatic)
            {
                spec.home.lengths[joint] = Length(*position);
            }
            else
            {
                spec.home.angles[joint] = Radians(*position);
            }
        }
    }
    ROBOTIK_TRY(readJointRates(spec, where, p_node.at("joints")));
    for (auto const& [name, node] : p_node.at("sensors").entries())
    {
        SensorDesc sensor_spec;
        ROBOTIK_TRY_ASSIGN(sensor_spec, sensor(where, name, node));
        spec.sensors.push_back(std::move(sensor_spec));
    }
    for (auto const& [name, node] : p_node.at("actuators").entries())
    {
        ActuatorDesc actuator_spec;
        ROBOTIK_TRY_ASSIGN(actuator_spec, actuator(where, name, node));
        spec.actuators.push_back(std::move(actuator_spec));
    }
    spec.touches = p_node.strings("touches");
    return success();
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
//! being read, to refuse a loop.
static Result<ConfigNode> expandRobot(std::filesystem::path const& p_file,
                                      std::string p_name,
                                      bool p_in_pack,
                                      AssetResolver const& p_assets,
                                      std::vector<std::string>& p_chain)
{
    std::string const file_name = p_file.filename().string();
    ConfigNode loaded;
    ROBOTIK_TRY_ASSIGN(loaded, within(file_name, ConfigNode::load(p_file)));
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
    ROBOTIK_TRY(robot.checkKeys(
        { "use", "model", "home", "joints", "sensors", "actuators" }, where));
    std::string const use = robot.text("use");
    std::string const model = robot.text("model");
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
            base, expandRobot(p_file, use, p_in_pack, p_assets, p_chain));
    }
    else
    {
        std::filesystem::path file;
        ROBOTIK_TRY_ASSIGN(file, within(where, p_assets.resolveRobot(use)));
        ROBOTIK_TRY_ASSIGN(base,
                           expandRobot(file,
                                       use.substr(use.rfind('.') + 1U),
                                       true,
                                       p_assets,
                                       p_chain));
    }
    p_chain.pop_back();
    return overlay(base, without(robot, "use"));
}

// -----------------------------------------------------------------------------
//! The entity @p_node laid over the robot it names with @c use: (a robot
//! id of a pack, or the path of a robot file of the package that holds one
//! robot); @p_node itself when it names none.
static Result<ConfigNode>
withRobotFile(std::string const& p_where,
              ConfigNode const& p_node,
              std::filesystem::path const& p_directory,
              AssetResolver const& p_assets)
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
    std::filesystem::path file;
    std::string name;
    if (path)
    {
        ROBOTIK_TRY_ASSIGN(
            file, within(p_where, packageFile(p_directory, reference)));
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(file,
                           within(p_where, p_assets.resolveRobot(reference)));
        name = reference.substr(reference.rfind('.') + 1U);
    }
    std::vector<std::string> chain;
    ConfigNode robot;
    ROBOTIK_TRY_ASSIGN(
        robot,
        within(p_where, expandRobot(file, name, !path, p_assets, chain)));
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
    ConfigNode node;
    ROBOTIK_TRY_ASSIGN(node,
                       withRobotFile(where, p_node, p_directory, p_assets));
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
    ROBOTIK_TRY(
        p_world.checkKeys({ "id", "floor", "cell", "entities" }, where));
    ConfigNode const& floor = p_world.at("floor");
    if (floor.isMap())
    {
        ROBOTIK_TRY(floor.checkKeys({ "friction" }, where + ", floor"));
        world.floor = true;
        ROBOTIK_TRY_ASSIGN(world.floor_friction, floor.number("friction", 1.0));
    }
    else if (!floor.isNull())
    {
        ROBOTIK_TRY_ASSIGN(world.floor,
                           within(where, p_world.flag("floor", false)));
    }
    // The devices fixed to the cell: a camera above the table.
    if (ConfigNode const& cell = p_world.at("cell"); !cell.isNull())
    {
        std::string const at = where + ", cell";
        ROBOTIK_TRY(cell.checkKeys({ "sensors", "actuators" }, at));
        for (auto const& [name, node] : cell.at("sensors").entries())
        {
            SensorDesc spec;
            ROBOTIK_TRY_ASSIGN(spec, sensor(at, name, node));
            world.sensors.push_back(std::move(spec));
        }
        for (auto const& [name, node] : cell.at("actuators").entries())
        {
            ActuatorDesc spec;
            ROBOTIK_TRY_ASSIGN(spec, actuator(at, name, node));
            world.actuators.push_back(std::move(spec));
        }
    }
    // No entities: a cell of devices only (validate asks for one of them).
    ConfigNode const& entities = p_world.at("entities");
    if (!entities.isNull() && !entities.isSequence())
    {
        return fail(where, "entities must be a list");
    }
    for (ConfigNode const& node : entities.items())
    {
        EntityDesc spec;
        ROBOTIK_TRY_ASSIGN(spec, entity(where, node, p_directory, p_assets));
        world.entities.push_back(std::move(spec));
    }
    // The rules shared with a description written in C++.
    ROBOTIK_TRY(validate(world));
    return world;
}

// -----------------------------------------------------------------------------
Result<CellDesc> loadWorld(std::filesystem::path const& p_path,
                           AssetResolver const& p_assets)
{
    ConfigNode file;
    ROBOTIK_TRY_ASSIGN(file, ConfigNode::load(p_path));
    if (!file.has("world"))
    {
        return failure(p_path.string() + ": no 'world:' section");
    }
    std::filesystem::path root;
    ROBOTIK_TRY_ASSIGN(root, packageRoot(p_path));
    return readWorld(file.at("world"), root, p_assets);
}

} // namespace robotik
