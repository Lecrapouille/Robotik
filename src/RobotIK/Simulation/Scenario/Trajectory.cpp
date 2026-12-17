// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Trajectory.hpp"

#include "RobotIK/Simulation/Assets/Config.hpp"

#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <unordered_map>

namespace robotik
{

//! Kind of each joint of the robots and tools of a world, by name.
using JointKinds = std::unordered_map<std::string, JointType>;

// -----------------------------------------------------------------------------
//! Reads a YAML sequence of numbers.
static Result<std::vector<double>> numbers(ConfigNode const& p_node)
{
    std::vector<double> result;
    for (ConfigNode const& item : p_node.items())
    {
        std::optional<double> const value = item.asNumber();
        if (!value)
        {
            return failure("'" + item.scalar() + "' is not a number");
        }
        result.push_back(*value);
    }
    return result;
}

// -----------------------------------------------------------------------------
//! The joints of every robot and tool of @p_world. A name used by two models
//! with two kinds is left out, so using it is an error.
static Result<JointKinds> jointKinds(CellDesc const& p_world)
{
    JointKinds kinds;
    std::vector<std::string> ambiguous;
    for (EntityDesc const& entity : p_world.entities)
    {
        if ((entity.type != EntityDesc::Type::Robot &&
             entity.type != EntityDesc::Type::Tool) ||
            entity.model.empty())
        {
            continue;
        }
        auto types = readJointTypes(entity.model);
        if (!types)
        {
            return failure(entity.id + ": " + types.error());
        }
        for (auto const& [name, type] : types.value())
        {
            auto const [found, added] = kinds.emplace(name, type);
            bool const slides = type == JointType::Prismatic;
            if (!added && (found->second == JointType::Prismatic) != slides)
            {
                ambiguous.push_back(name);
            }
        }
    }
    for (std::string const& name : ambiguous)
    {
        kinds.erase(name);
    }
    return kinds;
}

// -----------------------------------------------------------------------------
//! Puts one joint value in a posture, in the unit of the joint.
static Result<void> setJoint(JointPosture& p_posture,
                             JointKinds const& p_kinds,
                             std::string const& p_name,
                             double p_value)
{
    auto const found = p_kinds.find(p_name);
    if (found == p_kinds.end())
    {
        return failure("'" + p_name +
                       "' is not a moving joint of a robot or a tool of the "
                       "world (or two models give it two kinds)");
    }
    if (found->second == JointType::Prismatic)
    {
        p_posture.lengths[p_name] = Length(p_value);
    }
    else
    {
        p_posture.angles[p_name] = Radians(p_value);
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads a map of joint values (`{ joint1: 0.5 }`).
static Result<JointPosture> posture(ConfigNode const& p_node,
                                    JointKinds const& p_kinds)
{
    JointPosture result;
    for (auto const& [name, value] : p_node.entries())
    {
        std::optional<double> const number = value.asNumber();
        if (!number)
        {
            return failure(name + " is not a number");
        }
        ROBOTIK_TRY(setJoint(result, p_kinds, name, *number));
    }
    return result;
}

// -----------------------------------------------------------------------------
//! Reads an optional duration; @p_default when the key is missing.
static Result<std::optional<Seconds>> duration(ConfigNode const& p_node,
                                               std::optional<Seconds> p_default)
{
    if (!p_node.has("duration"))
    {
        return p_default;
    }
    double value = 0.0;
    ROBOTIK_TRY_ASSIGN(value, p_node.number("duration", 0.0));
    if (!(value > 0.0))
    {
        return failure("duration must be more than 0 s");
    }
    return std::optional<Seconds>(Seconds(value));
}

// -----------------------------------------------------------------------------
//! Reads a cartesian trajectory.
static Result<CartesianTrajectory> cartesian(ConfigNode const& p_node,
                                             JointKinds const& p_kinds,
                                             std::optional<Seconds> p_duration)
{
    CartesianTrajectory trajectory;
    trajectory.frame = p_node.text("frame");
    trajectory.tool_frame = p_node.text("tool_frame");
    std::string const path = p_node.text("path", "joint");
    if (path == "linear")
    {
        trajectory.path = CartesianTrajectory::Path::Linear;
    }
    else if (path != "joint")
    {
        return failure("path must be joint or linear");
    }
    Pose orientation;
    ROBOTIK_TRY_ASSIGN(orientation, p_node.pose("orientation"));
    for (ConfigNode const& point : p_node.at("points").items())
    {
        CartesianWaypoint waypoint;
        waypoint.pose = Pose{ Vector3::ZERO, orientation.rotation };
        waypoint.duration = p_duration;
        if (point.isMap())
        {
            ROBOTIK_TRY(point.checkKeys(
                { "label", "position", "rpy", "quaternion", "duration", "seed" },
                "point"));
            waypoint.label = point.text("label");
            Pose const read = waypoint.pose;
            ROBOTIK_TRY_ASSIGN(waypoint.pose, point.asPose());
            if (!point.has("rpy") && !point.has("quaternion"))
            {
                waypoint.pose.rotation = read.rotation;
            }
            ROBOTIK_TRY_ASSIGN(waypoint.duration, duration(point, p_duration));
            if (point.has("seed"))
            {
                JointPosture seed;
                ROBOTIK_TRY_ASSIGN(seed, posture(point.at("seed"), p_kinds));
                waypoint.seed = std::move(seed);
            }
            trajectory.waypoints.push_back(std::move(waypoint));
            continue;
        }
        std::vector<double> xyz;
        ROBOTIK_TRY_ASSIGN(xyz, numbers(point));
        if (xyz.size() != 3U)
        {
            return failure("a cartesian point is [x, y, z] or a map");
        }
        waypoint.pose.position = Vector3(xyz[0], xyz[1], xyz[2]);
        trajectory.waypoints.push_back(std::move(waypoint));
    }
    return trajectory;
}

// -----------------------------------------------------------------------------
//! Reads a joint trajectory.
static Result<JointTrajectory> joint(ConfigNode const& p_node,
                                     JointKinds const& p_kinds,
                                     std::optional<Seconds> p_duration)
{
    JointTrajectory trajectory;
    std::vector<std::string> const names = p_node.strings("joints");
    for (ConfigNode const& point : p_node.at("points").items())
    {
        JointWaypoint waypoint;
        waypoint.duration = p_duration;
        if (point.isMap())
        {
            ROBOTIK_TRY(point.checkKeys({ "label", "duration", "posture" },
                                        "point"));
            waypoint.label = point.text("label");
            ROBOTIK_TRY_ASSIGN(waypoint.duration, duration(point, p_duration));
            ROBOTIK_TRY_ASSIGN(waypoint.posture,
                               posture(point.at("posture"), p_kinds));
            if (isEmpty(waypoint.posture))
            {
                return failure("a point gives the value of one joint or more");
            }
            trajectory.waypoints.push_back(std::move(waypoint));
            continue;
        }
        if (names.empty())
        {
            return failure("a list point needs the names under 'joints:'");
        }
        std::vector<double> values;
        ROBOTIK_TRY_ASSIGN(values, numbers(point));
        if (values.size() != names.size())
        {
            return failure("every point gives one value per joint");
        }
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            ROBOTIK_TRY(setJoint(waypoint.posture, p_kinds, names[i], values[i]));
        }
        trajectory.waypoints.push_back(std::move(waypoint));
    }
    return trajectory;
}

// -----------------------------------------------------------------------------
//! Reads the trajectory section; errors are prefixed by the caller.
static Result<Trajectory> readTrajectory(std::filesystem::path const& p_file,
                                         CellDesc const& p_world)
{
    ConfigNode root;
    ROBOTIK_TRY_ASSIGN(root, ConfigNode::load(p_file));
    ROBOTIK_TRY(root.checkKeys({ "trajectory" }, "file"));
    ConfigNode const& node = root.at("trajectory");
    if (!node.isMap())
    {
        return failure("no 'trajectory:' section");
    }
    ROBOTIK_TRY(node.checkKeys({ "type",
                                 "frame",
                                 "tool_frame",
                                 "path",
                                 "orientation",
                                 "duration",
                                 "joints",
                                 "points" },
                               "trajectory"));
    if (!node.at("points").isSequence() || node.at("points").items().empty())
    {
        return failure("points must be a non-empty list");
    }
    std::optional<Seconds> all;
    ROBOTIK_TRY_ASSIGN(all, duration(node, std::nullopt));
    JointKinds kinds;
    ROBOTIK_TRY_ASSIGN(kinds, jointKinds(p_world));
    std::string const type = node.text("type", "cartesian");
    if (type == "cartesian")
    {
        ROBOTIK_TRY_LET(path, cartesian(node, kinds, all));
        return Trajectory(std::move(path));
    }
    if (type == "joint")
    {
        ROBOTIK_TRY_LET(path, joint(node, kinds, all));
        return Trajectory(std::move(path));
    }
    return failure("type must be cartesian or joint");
}

// -----------------------------------------------------------------------------
Result<Trajectory> loadTrajectory(std::filesystem::path const& p_path,
                                  CellDesc const& p_world)
{
    std::filesystem::path const file =
        std::filesystem::absolute(p_path).lexically_normal();
    Result<Trajectory> read = readTrajectory(file, p_world);
    if (!read)
    {
        return failure(file.string() + ": " + read.error());
    }
    return read;
}

// --- Writing ----------------------------------------------------------------

// -----------------------------------------------------------------------------
//! A text between double quotes, for YAML.
static std::string quoted(std::string const& p_text)
{
    std::string result = "\"";
    for (char const c : p_text)
    {
        if (c == '"' || c == '\\')
        {
            result += '\\';
        }
        result += c;
    }
    return result + "\"";
}

// -----------------------------------------------------------------------------
//! `{ joint1: 0.1, joint2: 0.2 }`, names in alphabetical order.
static std::string postureText(JointPosture const& p_posture)
{
    std::map<std::string, double> sorted;
    for (auto const& [name, angle] : p_posture.angles)
    {
        sorted[name] = angle.value();
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        sorted[name] = length.value();
    }
    std::ostringstream text;
    text << std::setprecision(17) << "{ ";
    char const* separator = "";
    for (auto const& [name, value] : sorted)
    {
        text << separator << name << ": " << value;
        separator = ", ";
    }
    text << " }";
    return text.str();
}

// -----------------------------------------------------------------------------
//! `label: "a", ` and `duration: 2, ` when they are set.
static std::string commonText(std::string const& p_label,
                              std::optional<Seconds> p_duration)
{
    std::ostringstream text;
    text << std::setprecision(17);
    if (!p_label.empty())
    {
        text << "label: " << quoted(p_label) << ", ";
    }
    if (p_duration)
    {
        text << "duration: " << p_duration->value() << ", ";
    }
    return text.str();
}

// -----------------------------------------------------------------------------
Result<void> saveTrajectory(std::filesystem::path const& p_path,
                            Trajectory const& p_trajectory)
{
    std::ostringstream text;
    text << std::setprecision(17) << "trajectory:\n";
    if (auto const* path = std::get_if<JointTrajectory>(&p_trajectory))
    {
        text << "  type: joint\n  points:\n";
        for (JointWaypoint const& waypoint : path->waypoints)
        {
            text << "    - { " << commonText(waypoint.label, waypoint.duration)
                 << "posture: " << postureText(waypoint.posture) << " }\n";
        }
    }
    else
    {
        auto const& cartesian = std::get<CartesianTrajectory>(p_trajectory);
        text << "  type: cartesian\n";
        if (!cartesian.frame.empty())
        {
            text << "  frame: " << quoted(cartesian.frame) << "\n";
        }
        if (!cartesian.tool_frame.empty())
        {
            text << "  tool_frame: " << quoted(cartesian.tool_frame) << "\n";
        }
        text << "  path: "
             << (cartesian.path == CartesianTrajectory::Path::Linear ? "linear"
                                                                      : "joint")
             << "\n  points:\n";
        for (CartesianWaypoint const& waypoint : cartesian.waypoints)
        {
            Pose const& pose = waypoint.pose;
            text << "    - { " << commonText(waypoint.label, waypoint.duration)
                 << "position: [" << pose.position.x << ", " << pose.position.y
                 << ", " << pose.position.z << "], quaternion: ["
                 << pose.rotation.w << ", " << pose.rotation.x << ", "
                 << pose.rotation.y << ", " << pose.rotation.z << "]";
            if (waypoint.seed)
            {
                text << ", seed: " << postureText(*waypoint.seed);
            }
            text << " }\n";
        }
    }
    std::ofstream file(p_path);
    if (!file)
    {
        return failure(p_path.string() + ": cannot write the file");
    }
    file << text.str();
    if (!file)
    {
        return failure(p_path.string() + ": cannot write the file");
    }
    return success();
}

} // namespace robotik
