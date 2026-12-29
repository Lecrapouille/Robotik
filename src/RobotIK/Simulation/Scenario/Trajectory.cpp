// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/Trajectory.hpp"

#include "RobotIK/Common/Text.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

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
//! Reads a number.
static Result<double> number(ConfigNode const& p_node)
{
    if (std::optional<double> const value = p_node.asNumber())
    {
        return *value;
    }
    return failure("'" + p_node.scalar() + "' is not a number");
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
        ROBOTIK_TRY_LET(types, within(entity.id, readJointTypes(entity.model)));
        for (auto const& [name, type] : types)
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
        ROBOTIK_TRY_LET(position, within(name, number(value)));
        ROBOTIK_TRY(setJoint(result, p_kinds, name, position));
    }
    return result;
}

// -----------------------------------------------------------------------------
//! Reads the time of a move.
static Result<Seconds> duration(ConfigNode const& p_node)
{
    double const value = p_node.asNumber().value_or(0.0);
    if (!(value > 0.0))
    {
        return failure("duration must be more than 0 s");
    }
    return Seconds(value);
}

// -----------------------------------------------------------------------------
//! Reads a cartesian trajectory.
static Result<CartesianTrajectory> cartesian(ConfigNode const& p_node,
                                             JointKinds const& p_kinds,
                                             std::optional<Seconds> p_duration)
{
    using Path = CartesianTrajectory::Path;
    CartesianTrajectory trajectory;
    Pose orientation;
    ROBOTIK_TRY(p_node.get({ "frame", trajectory.frame }));
    ROBOTIK_TRY(p_node.get({ "tool_frame", trajectory.tool_frame }));
    ROBOTIK_TRY(p_node.get(
        { "path",
          trajectory.path,
          { { "joint", Path::Joint }, { "linear", Path::Linear } } }));
    ROBOTIK_TRY(p_node.get({ "orientation", orientation }));
    for (ConfigNode const& point : p_node.at("points").items())
    {
        CartesianWaypoint& waypoint = trajectory.waypoints.emplace_back();
        waypoint.duration = p_duration;
        if (point.isMap())
        {
            ROBOTIK_TRY(
                point.read("point",
                           { { "label", waypoint.label },
                             "position",
                             "rpy",
                             "quaternion",
                             { "duration", waypoint.duration, duration },
                             { "seed",
                               waypoint.seed,
                               [&](ConfigNode const& p_seed)
                               { return posture(p_seed, p_kinds); } } }));
            ROBOTIK_TRY_ASSIGN(waypoint.pose, point.asPose());
        }
        else
        {
            ROBOTIK_TRY_LET(xyz, readEach(point, number));
            if (xyz.size() != 3U)
            {
                return failure("a cartesian point is [x, y, z] or a map");
            }
            waypoint.pose.position = Vector3(xyz[0], xyz[1], xyz[2]);
        }
        if (!point.has("rpy") && !point.has("quaternion"))
        {
            waypoint.pose.rotation = orientation.rotation;
        }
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
        JointWaypoint& waypoint = trajectory.waypoints.emplace_back();
        waypoint.duration = p_duration;
        if (point.isMap())
        {
            ROBOTIK_TRY(
                point.read("point",
                           { { "label", waypoint.label },
                             { "duration", waypoint.duration, duration },
                             { "posture",
                               waypoint.posture,
                               [&](ConfigNode const& p_posture)
                               { return posture(p_posture, p_kinds); } } }));
            if (isEmpty(waypoint.posture))
            {
                return failure("a point gives the value of one joint or more");
            }
            continue;
        }
        if (names.empty())
        {
            return failure("a list point needs the names under 'joints:'");
        }
        ROBOTIK_TRY_LET(values, readEach(point, number));
        if (values.size() != names.size())
        {
            return failure("every point gives one value per joint");
        }
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            ROBOTIK_TRY(
                setJoint(waypoint.posture, p_kinds, names[i], values[i]));
        }
    }
    return trajectory;
}

// -----------------------------------------------------------------------------
//! Reads the trajectory section; errors are prefixed by the caller.
static Result<Trajectory> readTrajectory(std::filesystem::path const& p_file,
                                         CellDesc const& p_world)
{
    ROBOTIK_TRY_LET(node, ConfigNode::loadSection(p_file, "trajectory"));
    std::string type = "cartesian";
    std::optional<Seconds> all;
    ROBOTIK_TRY(node.read("trajectory",
                          { { "type", type },
                            "frame",
                            "tool_frame",
                            "path",
                            "orientation",
                            { "duration", all, duration },
                            "joints",
                            "points" }));
    if (node.at("points").items().empty())
    {
        return failure("points must be a non-empty list");
    }
    ROBOTIK_TRY_LET(kinds, jointKinds(p_world));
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
    return within(file.string(), readTrajectory(file, p_world));
}

// --- Writing ----------------------------------------------------------------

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
        text << "label: " << jsonText(p_label) << ", ";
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
            text << "  frame: " << jsonText(cartesian.frame) << "\n";
        }
        if (!cartesian.tool_frame.empty())
        {
            text << "  tool_frame: " << jsonText(cartesian.tool_frame) << "\n";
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
