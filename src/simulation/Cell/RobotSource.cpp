// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Cell/RobotSource.hpp"
#include "RobotIK/Robot/Urdf.hpp"
#include "runtime/Common/Text.hpp"

#include <pugixml.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <map>
#include <sstream>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The shortest text that gives the same double back.
static std::string number(double p_value)
{
    if (std::isinf(p_value))
    {
        return std::string(p_value < 0.0 ? "-" : "") +
               "std::numeric_limits<double>::infinity()";
    }
    std::string text;
    for (int digits = 6; digits <= 17; ++digits)
    {
        text = formatNumber(p_value, digits);
        if (toNumber(text) == p_value)
        {
            break;
        }
    }
    return text.find_first_of(".e") == std::string::npos ? text + ".0" : text;
}

// -----------------------------------------------------------------------------
//! A value with its unit: "robotik::Length(0.1)".
static std::string quantity(char const* p_type, double p_value)
{
    return "robotik::" + std::string(p_type) + "(" + number(p_value) + ")";
}

// -----------------------------------------------------------------------------
//! An id as a C++ name.
static std::string identifier(std::string_view p_id)
{
    std::string name(p_id);
    for (char& letter : name)
    {
        letter = std::isalnum(static_cast<unsigned char>(letter)) != 0 ? letter
                                                                       : '_';
    }
    return name.empty() ||
                   std::isdigit(static_cast<unsigned char>(name.front())) != 0
               ? "r" + name
               : name;
}

// -----------------------------------------------------------------------------
//! "{ \"a\", \"b\" }".
static std::string names(std::vector<std::string> const& p_names)
{
    return "{ " +
           joined(p_names,
                  ", ",
                  [](std::string const& p_name) { return jsonText(p_name); }) +
           " }";
}

// -----------------------------------------------------------------------------
//! The posture at the start. In the order of the names: a table without order
//! would give another text at each build.
static std::string home(JointPosture const& p_home)
{
    if (isEmpty(p_home))
    {
        return "    p_robot.hold();\n";
    }
    auto const table = [](auto const& p_values, char const* p_type)
    {
        std::string text;
        for (auto const& [joint, value] :
             std::map(p_values.begin(), p_values.end()))
        {
            text += "            { " + jsonText(joint) + ", " +
                    quantity(p_type, value.value()) + " },\n";
        }
        return text.empty() ? "{}" : "{\n" + text + "        }";
    };
    return "    p_robot.hold({\n        .angles = " +
           table(p_home.angles, "Radians") +
           ",\n        .lengths = " + table(p_home.lengths, "Length") +
           ",\n    });\n";
}

// -----------------------------------------------------------------------------
//! The acceleration and the jerk of the joints.
static std::string rates(JointRateLimits const& p_rates)
{
    std::string text;
    auto const write = [&text](auto const& p_values,
                               std::string const& p_kind,
                               std::string const& p_unit)
    {
        for (auto const& [joint, rate] :
             std::map(p_values.begin(), p_values.end()))
        {
            text += "    joints.setRateLimits(joints.require" + p_kind + "(" +
                    jsonText(joint) + "),\n        robotik::AccelerationOf<" +
                    p_unit + ">(" + number(rate.acceleration.value()) +
                    "),\n        robotik::JerkOf<" + p_unit + ">(" +
                    number(rate.jerk.value()) + "));\n";
        }
    };
    write(p_rates.angles, "Revolute", "robotik::Radians");
    write(p_rates.lengths, "Prismatic", "robotik::Length");
    return text.empty() ? text
                        : "    robotik::JointSet& joints = "
                          "p_robot.robot().getJoints();\n" +
                              text;
}

// -----------------------------------------------------------------------------
//! The wheels of a mobile base, then the base.
static std::string mobileBase(ActuatorDesc const& p_base)
{
    WheelLayout const& layout = *p_base.wheels;
    std::string text =
        "    {\n        robotik::WheelLayout::Wheel const wheels[] = {\n";
    for (std::size_t i = 0U; i < layout.countWheels(); ++i)
    {
        WheelLayout::Wheel const& wheel = layout.getWheel(i);
        bool const fixed = wheel.kind == WheelLayout::Wheel::Kind::Fixed;
        text += "            { .x = " + quantity("Length", wheel.x.value()) +
                ",\n              .y = " + quantity("Length", wheel.y.value()) +
                ",\n              .forward = " + number(wheel.forward) +
                ",\n              .lateral = " + number(wheel.lateral) +
                ",\n              .radius = " +
                quantity("Length", wheel.radius.value()) +
                ",\n              .kind = robotik::WheelLayout::Wheel::Kind::" +
                (fixed ? "Fixed" : "Omni") + " },\n";
    }
    return text +
           "        };\n"
           "        ROBOTIK_TRY_LET(layout, "
           "robotik::WheelLayout::create(wheels));\n"
           "        p_robot.addActuator<robotik::MobileBase>(\n            " +
           jsonText(p_base.name) +
           ",\n            layout,\n            std::vector<std::string>" +
           names(p_base.joints) +
           ",\n            robotik::MobileBase::Limits{\n"
           "                .speed = " +
           quantity("LinearVelocity", p_base.limits.speed.value()) +
           ",\n                .turn = " +
           quantity("AngularVelocity", p_base.limits.turn.value()) +
           ",\n                .wheel = " +
           quantity("AngularVelocity", p_base.limits.wheel.value()) +
           " });\n    }\n";
}

// -----------------------------------------------------------------------------
//! One actuator, as RoboticCell::buildDevices adds it.
static std::string actuator(ActuatorDesc const& p_actuator)
{
    auto const add = [&](std::string const& p_type, std::string const& p_rest)
    {
        return "    p_robot.addActuator<robotik::" + p_type + ">(" +
               jsonText(p_actuator.name) + p_rest + ");\n";
    };
    switch (p_actuator.type)
    {
        case ActuatorDesc::Type::JointGroup:
            return add("JointGroup",
                       ", std::vector<std::string>" + names(p_actuator.joints));
        case ActuatorDesc::Type::Motor:
            return add("Motor", ", " + jsonText(p_actuator.joints.front()));
        case ActuatorDesc::Type::Vacuum:
            return add("VacuumGripper",
                       ", " + jsonText(p_actuator.link) + ", " +
                           quantity("Length", p_actuator.length.value()));
        case ActuatorDesc::Type::Speaker:
            return add("Speaker", "");
        case ActuatorDesc::Type::MobileBase:
            break;
    }
    return mobileBase(p_actuator);
}

// -----------------------------------------------------------------------------
//! The URDF of a robot without what it looks like: the program computes where
//! the links are, it draws nothing and touches nothing.
static Result<std::string> bareUrdf(std::filesystem::path const& p_file)
{
    pugi::xml_document document;
    if (pugi::xml_parse_result const parsed =
            document.load_file(p_file.string().c_str());
        !parsed)
    {
        return failure("'" + p_file.string() + "': " + parsed.description());
    }
    pugi::xml_node robot = document.child("robot");
    for (char const* const unused : { "material", "gazebo", "transmission" })
    {
        while (robot.remove_child(unused))
        {
        }
    }
    for (pugi::xml_node link : robot.children("link"))
    {
        for (char const* const shape : { "visual", "collision" })
        {
            while (link.remove_child(shape))
            {
            }
        }
    }
    std::ostringstream text;
    robot.print(text, "  ");
    return text.str();
}

// -----------------------------------------------------------------------------
//! Refuses a namespace that would not compile, or that two robots would share.
//! @param p_robots Ids of the robots of the world.
//! @param p_from_id The name comes from the id, not from the command line.
static Result<void> checkNamespace(std::string const& p_name,
                                   std::vector<std::string> const& p_robots,
                                   std::string const& p_robot,
                                   bool p_from_id)
{
    static constexpr std::string_view WORDS[] = {
        "alignas",       "alignof",     "and",
        "and_eq",        "asm",         "auto",
        "bitand",        "bitor",       "bool",
        "break",         "case",        "catch",
        "char",          "char16_t",    "char32_t",
        "char8_t",       "class",       "co_await",
        "co_return",     "co_yield",    "compl",
        "concept",       "const",       "const_cast",
        "consteval",     "constexpr",   "constinit",
        "continue",      "decltype",    "default",
        "delete",        "do",          "double",
        "dynamic_cast",  "else",        "enum",
        "explicit",      "export",      "extern",
        "false",         "float",       "for",
        "friend",        "goto",        "if",
        "inline",        "int",         "long",
        "mutable",       "namespace",   "new",
        "noexcept",      "not",         "not_eq",
        "nullptr",       "operator",    "or",
        "or_eq",         "private",     "protected",
        "public",        "register",    "reinterpret_cast",
        "requires",      "return",      "short",
        "signed",        "sizeof",      "static",
        "static_assert", "static_cast", "struct",
        "switch",        "template",    "this",
        "thread_local",  "throw",       "true",
        "try",           "typedef",     "typeid",
        "typename",      "union",       "unsigned",
        "using",         "virtual",     "void",
        "volatile",      "wchar_t",     "while",
        "xor",           "xor_eq"
    };
    std::string const where = "namespace '" + p_name + "': ";
    if (p_name != identifier(p_name))
    {
        return failure(where +
                       "letters, digits and _ only, and no digit first");
    }
    if (std::ranges::find(WORDS, p_name) != std::end(WORDS))
    {
        return failure(where + "a word of C++, give another one");
    }
    for (std::string const& other : p_robots)
    {
        if (p_from_id && other != p_robot && identifier(other) == p_name)
        {
            return failure(where + "robots '" + p_robot + "' and '" + other +
                           "' would share it, give another one");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<RobotSource> writeRobotSource(CellDesc const& p_world,
                                     std::string_view p_robot,
                                     std::string_view p_origin,
                                     std::string_view p_namespace)
{
    std::vector<std::string> known;
    EntityDesc const* robot = nullptr;
    for (EntityDesc const& entity : p_world.entities)
    {
        if (entity.type == EntityDesc::Type::Robot)
        {
            known.push_back(entity.id);
            robot = p_robot.empty() || entity.id == p_robot ? &entity : robot;
        }
    }
    if (robot == nullptr || (p_robot.empty() && known.size() > 1U))
    {
        return failure(known.empty()
                           ? "the world has no robot"
                           : (p_robot.empty()
                                  ? "which robot"
                                  : "no robot '" + std::string(p_robot) + "'") +
                                 ": " + choiceOf(known) + "?");
    }

    std::string const name =
        p_namespace.empty() ? identifier(robot->id) : std::string(p_namespace);
    ROBOTIK_TRY(checkNamespace(name, known, robot->id, p_namespace.empty()));
    ROBOTIK_TRY_LET(urdf, bareUrdf(robot->model));
    RobotSource source;
    source.files = robot->files;
    for (SensorDesc const& sensor : robot->sensors)
    {
        source.left_out.push_back("sensor " + sensor.name);
    }
    for (EntityDesc const& entity : p_world.entities)
    {
        if (entity.type == EntityDesc::Type::Tool && entity.attach &&
            entity.attach->parent == robot->id)
        {
            source.left_out.push_back("tool " + entity.id);
        }
    }
    std::string& text = source.text;
    text = "// Generated by robotik-gen from " + std::string(p_origin) +
           ". Do not edit: change that file.\n";
    if (!source.left_out.empty())
    {
        text += "// Not in this file, add it yourself: " +
                joined(source.left_out, ", ") + ".\n";
    }
    text += "\n#pragma once\n\n"
            "#include \"RobotIK/Common/Mobility/WheelLayout.hpp\"\n"
            "#include \"RobotIK/Common/Result.hpp\"\n"
            "#include \"RobotIK/Robot/Actuators.hpp\"\n"
            "#include \"RobotIK/Robot/Mobility/MobileBase.hpp\"\n"
            "#include \"RobotIK/Robot/RobotRuntime.hpp\"\n\n"
            "#include <limits>\n#include <string>\n#include <vector>\n\n"
            "namespace robots::" +
            name +
            "\n{\n\n"
            "//! Id of the robot in its world file.\n"
            "inline constexpr char const* ID = " +
            jsonText(robot->id) +
            ";\n"
            "//! Its robot model, as the world names it.\n"
            "inline constexpr char const* MODEL = " +
            jsonText(robot->model_ref) +
            ";\n"
            "//! The links and the joints of this model, without its shapes.\n"
            "inline constexpr char const* URDF = R\"urdf(" +
            urdf +
            ")urdf\";\n\n"
            "//! Gives the robot its posture at the start and its actuators.\n"
            "//! Call it before RobotTeam::activate. A joint that the model\n"
            "//! does not have is a mistake in the program, as everywhere.\n"
            "[[nodiscard]] inline robotik::Result<void>\n"
            "configure(robotik::RobotRuntime& p_robot)\n{\n" +
            home(robot->home) + rates(robot->joint_rates);
    for (ActuatorDesc const& one : robot->actuators)
    {
        text += actuator(one);
    }
    text +=
        "    return robotik::success();\n}\n\n} // namespace robots::" + name +
        "\n";
    return source;
}

// -----------------------------------------------------------------------------
//! A path in a Makefile: a space, a # or a $ has a meaning there.
static std::string inMakefile(std::filesystem::path const& p_file)
{
    std::string text;
    for (char const letter : p_file.generic_string())
    {
        if (letter == ' ' || letter == '#')
        {
            text += '\\';
        }
        text += letter;
        if (letter == '$')
        {
            text += '$';
        }
    }
    return text;
}

// -----------------------------------------------------------------------------
std::string writeMakeRule(std::filesystem::path const& p_target,
                          std::vector<std::filesystem::path> const& p_files)
{
    std::string needs;
    std::string alone; // A rule without command: a missing file is no error.
    for (std::filesystem::path const& file : p_files)
    {
        needs += " \\\n  " + inMakefile(file);
        alone += "\n" + inMakefile(file) + ":\n";
    }
    return inMakefile(p_target) + ":" + needs + "\n" + alone;
}

} // namespace robotik
