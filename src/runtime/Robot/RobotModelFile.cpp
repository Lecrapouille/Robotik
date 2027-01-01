// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotModelFile.cpp
//! Loads the robot model file (URDF) into a RobotRuntime: its joints, links
//! and tool. Setup only, never in the control cycle.
//!
//! @par Contract
//! - A file that cannot be read or that names a missing link still throws
//!   (std::runtime_error): this is the last source file of the robot library
//!   with exceptions of its own, apart from the third parties (Pinocchio,
//!   Ruckig). A Result is planned (ROADMAP-TEMPS-REEL.md, "Errors without
//!   exceptions"); until then, @c make check-no-exceptions skips this file.
// ****************************************************************************

#include "RobotIK/Robot/RobotRuntime.hpp"

#include "RobotIK/Robot/Kinematics.hpp"
#include "runtime/Robot/JointInternals.hpp"

#include <pugixml.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace robotik
{

//! Joint read from the robot model file: name, kind, child link, limits.
struct UrdfJoint
{
    std::string name;
    std::string type;
    std::string child;
    //! Limits of the position; none when the file gives none.
    std::optional<double> lower;
    std::optional<double> upper;
    //! Speed limit; zero when the file gives none.
    double velocity = 0.0;
};

//! Robot name, joints and links from the model file.
struct UrdfRobot
{
    std::string name;
    std::vector<UrdfJoint> joints;
    std::vector<std::string> links;
};

// -----------------------------------------------------------------------------
Result<Urdf> loadUrdf(std::filesystem::path const& p_file)
{
    std::ifstream file(p_file, std::ios::binary);
    std::ostringstream text;
    text << file.rdbuf();
    if (!file)
    {
        return failure("Failed to read URDF '" + p_file.string() + "'");
    }
    return Urdf{ text.str(), p_file };
}

// -----------------------------------------------------------------------------
std::string nameOf(Urdf const& p_urdf)
{
    return p_urdf.file.empty() ? "the URDF of the program"
                               : "URDF '" + p_urdf.file.string() + "'";
}

// -----------------------------------------------------------------------------
//! Read the robot name, joints and links from its model file.
static Result<UrdfRobot> parseUrdf(Urdf const& p_urdf)
{
    pugi::xml_document document;
    pugi::xml_parse_result const parsed =
        document.load_buffer(p_urdf.text.data(), p_urdf.text.size());
    if (!parsed)
    {
        return failure("Failed to parse " + nameOf(p_urdf) + ": " +
                       parsed.description());
    }
    pugi::xml_node const robot = document.child("robot");
    UrdfRobot result{ robot.attribute("name").as_string(), {}, {} };
    for (pugi::xml_node node : robot.children("link"))
    {
        result.links.emplace_back(node.attribute("name").as_string());
        // The physics (MuJoCo) reads STL and OBJ collision meshes, not
        // COLLADA: its own message ("no decoder found") names no link.
        for (pugi::xml_node collision : node.children("collision"))
        {
            std::string const mesh = collision.child("geometry")
                                         .child("mesh")
                                         .attribute("filename")
                                         .as_string();
            std::string extension =
                std::filesystem::path(mesh).extension().string();
            std::ranges::transform(extension,
                                   extension.begin(),
                                   [](unsigned char c)
                                   { return char(std::tolower(c)); });
            if (extension == ".dae")
            {
                return failure(nameOf(p_urdf) + ": link '" +
                               result.links.back() +
                               "': the physics cannot "
                               "read the COLLADA collision mesh '" +
                               mesh +
                               "': give an STL or OBJ file (a .dae file is "
                               "fine as a visual mesh)");
            }
        }
    }
    for (pugi::xml_node node : robot.children("joint"))
    {
        UrdfJoint joint{ node.attribute("name").as_string(),
                         node.attribute("type").as_string(),
                         node.child("child").attribute("link").as_string(),
                         std::nullopt,
                         std::nullopt,
                         0.0 };
        pugi::xml_node const limit = node.child("limit");
        // The URDF reader of Pinocchio refuses these joints with a message
        // that names neither the joint nor the attribute: say it here.
        bool const needs_limit =
            joint.type == "revolute" || joint.type == "prismatic";
        if (needs_limit && !limit)
        {
            return failure(nameOf(p_urdf) + ": joint '" + joint.name + "' (" +
                           joint.type +
                           ") has no <limit>: give lower, upper, velocity "
                           "and effort");
        }
        if (limit &&
            (!limit.attribute("velocity") || !limit.attribute("effort")))
        {
            return failure(nameOf(p_urdf) + ": joint '" + joint.name +
                           "': <limit> needs the attributes "
                           "velocity and effort (the speed and the force or "
                           "torque of the motor)");
        }
        if (limit)
        {
            if (pugi::xml_attribute const lower = limit.attribute("lower"))
            {
                joint.lower = lower.as_double();
            }
            if (pugi::xml_attribute const upper = limit.attribute("upper"))
            {
                joint.upper = upper.as_double();
            }
            joint.velocity = limit.attribute("velocity").as_double(0.0);
        }
        result.joints.push_back(std::move(joint));
    }
    return result;
}

// -----------------------------------------------------------------------------
//! True for a revolute, continuous or prismatic joint.
static bool moving(std::string_view p_type)
{
    return p_type == "revolute" || p_type == "continuous" ||
           p_type == "prismatic";
}

// -----------------------------------------------------------------------------
Result<std::unordered_map<std::string, JointType>>
readJointTypes(std::filesystem::path const& p_urdf)
{
    using Types = std::unordered_map<std::string, JointType>;
    ROBOTIK_TRY_LET(source, loadUrdf(p_urdf));
    ROBOTIK_TRY_LET(urdf, parseUrdf(source));
    Types types;
    for (UrdfJoint const& joint : urdf.joints)
    {
        if (joint.type == "revolute")
        {
            types.emplace(joint.name, JointType::Revolute);
        }
        else if (joint.type == "continuous")
        {
            types.emplace(joint.name, JointType::Continuous);
        }
        else if (joint.type == "prismatic")
        {
            types.emplace(joint.name, JointType::Prismatic);
        }
    }
    return types;
}

// -----------------------------------------------------------------------------
//! Add a moving joint to @p_joints with the limits of the model file. A
//! missing limit is infinite; a continuous joint has none; a speed of zero
//! means no limit; the effort is not limited (the rules of the URDF loader
//! of Compages, which drew the robot before).
static void addJoint(JointSet& p_joints, UrdfJoint const& p_joint)
{
    double const infinity = std::numeric_limits<double>::infinity();
    bool const continuous = p_joint.type == "continuous";
    double const lower =
        continuous ? -infinity : p_joint.lower.value_or(-infinity);
    double const upper =
        continuous ? infinity : p_joint.upper.value_or(infinity);
    double const velocity =
        p_joint.velocity > 0.0 ? p_joint.velocity : infinity;
    if (p_joint.type == "prismatic")
    {
        (void)JointInternals::add(
            p_joints,
            p_joint.name,
            PrismaticLimits{ .lower = Length(lower),
                             .upper = Length(upper),
                             .velocity = LinearVelocity(velocity),
                             .effort = Force(infinity) });
        return;
    }
    (void)JointInternals::add(
        p_joints,
        p_joint.name,
        RevoluteLimits{ .lower = Radians(lower),
                        .upper = Radians(upper),
                        .velocity = AngularVelocity(velocity),
                        .effort = Torque(infinity) },
        std::isinf(lower) && std::isinf(upper));
}

// -----------------------------------------------------------------------------
//! True when the model file has a link of this name.
static bool hasLink(UrdfRobot const& p_urdf, std::string_view p_name)
{
    return std::ranges::find(p_urdf.links, p_name) != p_urdf.links.end();
}

// -----------------------------------------------------------------------------
RobotRuntime::RobotRuntime(std::filesystem::path const& p_urdf,
                           ToolMount const& p_tool,
                           std::shared_ptr<ResourceManager> p_resources)
    : RobotRuntime(require(loadUrdf(p_urdf)), p_tool, std::move(p_resources))
{
}

// -----------------------------------------------------------------------------
RobotRuntime::RobotRuntime(Urdf const& p_urdf,
                           ToolMount const& p_tool,
                           std::shared_ptr<ResourceManager> p_resources)
    : m_in_cell(p_resources != nullptr),
      m_robot(p_urdf, p_tool, std::move(p_resources)),
      m_tool(p_tool)
{
    UrdfRobot const urdf = require(parseUrdf(p_urdf));
    Robot::Model model;
    model.name = urdf.name;
    model.urdf = p_urdf.file;
    model.urdf_text = p_urdf.text;
    model.tool_urdf = p_tool.urdf;
    m_robot.m_id = model.name;

    Kinematics const& kinematics = m_robot.m_kinematics;
    std::string tcp;
    std::string tool0;
    std::string end_effector;
    // Moving joints of a chain join this robot. A mounted tool therefore adds
    // its own axes (a finger, a spindle).
    auto adopt = [&](UrdfRobot const& p_chain, bool p_frames)
    {
        for (UrdfJoint const& joint : p_chain.joints)
        {
            if (!moving(joint.type))
            {
                // A fixed joint may name the frame of the tool.
                if (!p_frames)
                {
                    continue;
                }
                if (joint.child == "tcp")
                {
                    tcp = joint.child;
                }
                else if (joint.child == "tool0")
                {
                    tool0 = joint.child;
                }
                else if (joint.child == "end_effector")
                {
                    end_effector = joint.child;
                }
                continue;
            }

            // The rows of the model and of the joints have the same order.
            if (!hasLink(p_chain, joint.child))
            {
                throw std::runtime_error("URDF has no link '" + joint.child +
                                         "' for joint '" + joint.name + "'");
            }
            addJoint(m_robot.m_joints, joint);
            model.joints.push_back(joint.name);
            model.links.push_back(joint.child);
            model.q_indices.push_back(kinematics.qIndex(joint.name));
            model.v_indices.push_back(kinematics.vIndex(joint.name));
            if (p_frames)
            {
                model.tool = joint.child;
            }
        }
    };
    adopt(urdf, true);

    // The tool frame, by its usual names; else the last moving link.
    if (!tcp.empty())
    {
        model.tool = tcp;
    }
    else if (!tool0.empty())
    {
        model.tool = tool0;
    }
    else if (!end_effector.empty())
    {
        model.tool = end_effector;
    }

    // A mounted tool adds its joints, and its own tip when it has one.
    if (hasTool(p_tool))
    {
        UrdfRobot const tool =
            require(parseUrdf(require(loadUrdf(p_tool.urdf))));
        if (hasLink(urdf, "tcp") || hasLink(tool, "tcp"))
        {
            model.tool = "tcp";
        }
        adopt(tool, false);
    }
    m_robot.m_model = std::move(model);
    m_robot.updateKinematics();
}

} // namespace robotik
