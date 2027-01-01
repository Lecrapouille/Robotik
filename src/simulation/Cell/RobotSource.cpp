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
//! The words that C++ keeps for itself: none is a name.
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

// -----------------------------------------------------------------------------
static bool isWord(std::string_view p_name)
{
    return std::ranges::find(WORDS, p_name) != std::end(WORDS);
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
//! One line per joint of a table, "setup.<field>["joint1"] = <value>;". In the
//! order of the names: a table without order would give another text at each
//! build.
template <class Table, class Write>
static std::string
perJoint(char const* p_field, Table const& p_table, Write const& p_write)
{
    std::string text;
    for (auto const& [joint, value] : std::map(p_table.begin(), p_table.end()))
    {
        text += "    setup." + std::string(p_field) + "[" + jsonText(joint) +
                "] = " + p_write(value) + ";\n";
    }
    return text;
}

// -----------------------------------------------------------------------------
//! One line per joint, "setup.home.set("joint1", <value>);".
template <class Table, class Write>
static std::string perHome(Table const& p_table, Write const& p_write)
{
    std::string text;
    for (auto const& [joint, value] : std::map(p_table.begin(), p_table.end()))
    {
        text += "    setup.home.set(" + jsonText(joint) + ", " +
                p_write(value) + ");\n";
    }
    return text;
}

// -----------------------------------------------------------------------------
//! The posture at the start, and the acceleration and the jerk of the joints.
static std::string joints(JointPosture const& p_home,
                          JointRateLimits const& p_rates)
{
    auto const in = [](char const* p_type)
    {
        return [p_type](auto const& p_value)
        { return quantity(p_type, p_value.value()); };
    };
    auto const rates = [](std::string const& p_unit)
    {
        return [p_unit](auto const& p_rate)
        {
            return "{ robotik::AccelerationOf<robotik::" + p_unit + ">(" +
                   number(p_rate.acceleration.value()) +
                   "),\n        robotik::JerkOf<robotik::" + p_unit + ">(" +
                   number(p_rate.jerk.value()) + ") }";
        };
    };
    return perHome(p_home.angles, in("Radians")) +
           perHome(p_home.lengths, in("Length")) +
           perJoint("joint_rates.angles", p_rates.angles, rates("Radians")) +
           perJoint("joint_rates.lengths", p_rates.lengths, rates("Length"));
}

// -----------------------------------------------------------------------------
//! The wheels of a mobile base, one line of numbers each.
static std::string wheels(WheelLayout const& p_layout)
{
    std::string text =
        "        robotik::WheelLayout::Wheel const wheels[] = {\n";
    for (std::size_t i = 0U; i < p_layout.countWheels(); ++i)
    {
        WheelLayout::Wheel const& wheel = p_layout.wheel(i);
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
    return text + "        };\n"
                  "        ROBOTIK_TRY_LET(layout, "
                  "robotik::WheelLayout::create(wheels));\n";
}

// ****************************************************************************
//! Writes the description of one actuator, one function per kind: a new kind
//! without its function does not compile.
// ****************************************************************************
struct WriteKind
{
    // -------------------------------------------------------------------------
    std::string operator()(ActuatorDesc::JointGroup const& p_group) const
    {
        return p_group.joints.empty()
                   ? add("JointGroup{}")
                   : add("JointGroup{ " + names(p_group.joints) + " }");
    }

    // -------------------------------------------------------------------------
    std::string operator()(ActuatorDesc::Motor const& p_motor) const
    {
        return add("Motor{ " + jsonText(p_motor.joint) + " }");
    }

    // -------------------------------------------------------------------------
    std::string operator()(ActuatorDesc::Vacuum const& p_cup) const
    {
        return add("Vacuum{ " + jsonText(p_cup.link) + ", " +
                   quantity("Length", p_cup.length.value()) + " }");
    }

    // -------------------------------------------------------------------------
    std::string operator()(ActuatorDesc::Speaker const& /*p_speaker*/) const
    {
        return add("Speaker{}");
    }

    // -------------------------------------------------------------------------
    std::string operator()(ActuatorDesc::MobileBase const& p_base) const
    {
        MobileBase::Limits const& limits = p_base.limits;
        return "    {\n" + wheels(p_base.wheels) +
               add("MobileBase{\n              layout,\n              " +
                       names(p_base.joints) + ",\n              { " +
                       quantity("LinearVelocity", limits.speed.value()) +
                       ",\n" + "                " +
                       quantity("AngularVelocity", limits.turn.value()) +
                       ",\n" + "                " +
                       quantity("AngularVelocity", limits.wheel.value()) +
                       " } }",
                   "        ") +
               "    }\n";
    }

    // -------------------------------------------------------------------------
    std::string add(std::string const& p_kind,
                    std::string const& p_indent = "    ") const
    {
        return p_indent + "setup.actuators.push_back(\n" + p_indent + "    { " +
               jsonText(name) + ", robotik::ActuatorDesc::" + p_kind + " });\n";
    }

    std::string const& name;
};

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

// ****************************************************************************
//! A joint of the model and its field in the generated structure.
// ****************************************************************************
struct JointField
{
    std::string joint; //!< Name in the URDF.
    std::string field; //!< Name in C++.
    bool slides;       //!< True for a joint that slides.
};

// -----------------------------------------------------------------------------
//! The moving joints of a model, in the order of the file. A name that C++
//! refuses, or that another joint has already, gets a @c _ at its end.
static Result<std::vector<JointField>>
jointFields(std::filesystem::path const& p_model, std::string const& p_urdf)
{
    ROBOTIK_TRY_LET(types, readJointTypes(p_model));
    pugi::xml_document document;
    document.load_string(p_urdf.c_str()); // written by bareUrdf
    std::vector<JointField> fields;
    for (pugi::xml_node joint : document.child("robot").children("joint"))
    {
        std::string const name = joint.attribute("name").as_string();
        auto const found = types.find(name);
        if (found == types.end())
        {
            continue; // a fixed joint
        }
        std::string field = identifier(name);
        while (isWord(field) || field == "Joints" || field == "View" ||
               field == "robot" ||
               std::ranges::find(fields, field, &JointField::field) !=
                   fields.end())
        {
            field += '_';
        }
        fields.push_back(
            { name, field, found->second == JointType::Prismatic });
    }
    return fields;
}

// -----------------------------------------------------------------------------
//! The structure of the joints, and the function that fills it.
static std::string handles(std::vector<JointField> const& p_fields)
{
    std::string members;
    std::string bindings;
    for (JointField const& one : p_fields)
    {
        members += std::string("    robotik::") +
                   (one.slides ? "Prismatic " : "Revolute ") + one.field +
                   ";\n";
        bindings += "            { " + jsonText(one.joint) + ", found." +
                    one.field + " },\n";
    }
    return "//! The joints of the robot, one typed handle each (see bind).\n"
           "struct Joints\n{\n" +
           members +
           "};\n\n"
           "//! Finds all the joints, once, before the robot moves. A loop\n"
           "//! then uses the handles: no name, no search, and a wrong unit\n"
           "//! does not compile.\n"
           "//! @param p_joints robot.joints(), of a real or simulated robot.\n"
           "//! @return The handles, or the joints that this robot does not\n"
           "//!   have: the program was built for another one.\n"
           "[[nodiscard]] inline robotik::Result<Joints>\n"
           "bind(robotik::JointSet const& p_joints)\n{\n"
           "    Joints found;\n"
           "    ROBOTIK_TRY(robotik::bindJoints(\n"
           "        p_joints,\n"
           "        {\n" +
           bindings +
           "        }));\n"
           "    return found;\n}\n\n";
}

// ****************************************************************************
//! The class of an actuator, one function per kind: a new kind without its
//! function does not compile.
// ****************************************************************************
struct ClassOf
{
    // -----------------------------------------------------------------------------
    char const* operator()(ActuatorDesc::JointGroup const&) const
    {
        return "JointGroup";
    }
    // -----------------------------------------------------------------------------
    char const* operator()(ActuatorDesc::Motor const&) const
    {
        return "Motor";
    }
    // -----------------------------------------------------------------------------
    char const* operator()(ActuatorDesc::Vacuum const&) const
    {
        return "VacuumGripper";
    }
    // -----------------------------------------------------------------------------
    char const* operator()(ActuatorDesc::Speaker const&) const
    {
        return "Speaker";
    }
    // -----------------------------------------------------------------------------
    char const* operator()(ActuatorDesc::MobileBase const&) const
    {
        return "MobileBase";
    }
};

// -----------------------------------------------------------------------------
//! Checks that a name written in @c aliases: is free and that C++ accepts it. A
//! person chose it: an error is better than another name.
static Result<void> checkAlias(std::string const& p_alias,
                               std::vector<std::string> const& p_taken)
{
    std::string const where = "aliases." + p_alias + ": ";
    if (p_alias != identifier(p_alias) || isWord(p_alias))
    {
        return failure(where + "not a name for C++ (letters, digits and _)");
    }
    if (std::ranges::find(p_taken, p_alias) != p_taken.end())
    {
        return failure(where + "a joint or an actuator has this name already");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! The class that gives each part of the robot by its name, the function that
//! makes it, and the one that adds the robot to a cell.
static Result<std::string> viewOf(std::vector<JointField> const& p_fields,
                                  EntityDesc const& p_robot)
{
    std::string axes;
    std::string devices;
    std::string members;
    std::string search;
    std::vector<std::string> taken{ "robot", "Joints", "View" };
    auto const axis = [&axes](std::string const& p_name, JointField const& p_of)
    {
        std::string const unit = p_of.slides ? "Length" : "Radians";
        axes += "    [[nodiscard]] robotik::Axis<robotik::" + unit + "> " +
                p_name +
                "() const\n    {\n        return { "
                "m_robot->joints(), m_joints." +
                p_of.field + " };\n    }\n";
    };
    for (JointField const& one : p_fields)
    {
        axis(one.field, one);
        taken.push_back(one.field);
    }
    for (ActuatorDesc const& one : p_robot.actuators)
    {
        std::string name = identifier(one.name);
        while (isWord(name) || std::ranges::find(taken, name) != taken.end())
        {
            name += '_';
        }
        taken.push_back(name);
        std::string const type =
            std::string("robotik::") + std::visit(ClassOf{}, one.kind);
        devices += "    //! Actuator " + jsonText(one.name) +
                   ".\n"
                   "    [[nodiscard]] " +
                   type + "& " + name + "() const\n    {\n        return *m_" +
                   name + ";\n    }\n";
        members += "    " + type + "* m_" + name + " = nullptr;\n";
        search += "    made.m_" + name + " =\n        p_robot.findActuator<" +
                  type + ">(" + jsonText(one.name) +
                  ");\n"
                  "    if (made.m_" +
                  name +
                  " == nullptr)\n    {\n"
                  "        return robotik::failure(\n            \"robot '\" + "
                  "p_robot.id() +\n            \"' has no actuator '" +
                  one.name + "': call configure first\");\n    }\n";
    }
    for (auto const& [alias, joint] : p_robot.aliases)
    {
        ROBOTIK_TRY(checkAlias(alias, taken));
        taken.push_back(alias);
        auto const found =
            std::ranges::find(p_fields, joint, &JointField::joint);
        if (found != p_fields.end())
        {
            axes += "    //! Another name of " + jsonText(joint) + ".\n";
            axis(alias, *found);
        }
    }
    return "//! The robot by the names of its parts: a method for each joint "
           "and\n"
           "//! for each actuator. It holds no data of the robot, which must "
           "live\n"
           "//! longer. Nothing is searched after view().\n"
           "class View\n{\n"
           "    // The only function that fills it.\n"
           "    friend robotik::Result<View> view(robotik::Robot& p_robot);\n\n"
           "public:\n\n" +
           axes + devices +
           "    //! For what has no name here: poses, sensors, resources.\n"
           "    [[nodiscard]] robotik::Robot& robot() const\n    {\n"
           "        return *m_robot;\n    }\n\n"
           "private:\n\n"
           "    View(robotik::Robot& p_robot, Joints const& p_joints)\n"
           "        : m_robot(&p_robot), m_joints(p_joints)\n    {\n    }\n\n"
           "    robotik::Robot* m_robot;\n"
           "    Joints m_joints;\n" +
           members +
           "};\n\n"
           "//! Finds all the parts, once, before the robot moves.\n"
           "//! @param p_robot A real or a simulated robot, with its "
           "actuators.\n"
           "//! @return The view, or what this robot does not have.\n"
           "[[nodiscard]] inline robotik::Result<View>\n"
           "view(robotik::Robot& p_robot)\n{\n"
           "    ROBOTIK_TRY_LET(joints, bind(p_robot.joints()));\n"
           "    View made(p_robot, joints);\n" +
           search + "    return made;\n}\n\n";
}

// -----------------------------------------------------------------------------
//! The function that makes the robot of a program without simulator.
static constexpr char const* CREATE =
    "//! Adds the robot to a cell: its model, its posture, its actuators and "
    "its\n"
    "//! driver. Then call RoboticCell::activate: nothing has power before.\n"
    "//! @param p_driver What moves the motors.\n"
    "//! @param p_id Its name in the cell, for two robots of this kind.\n"
    "//! @return The robot by the names of its parts.\n"
    "//! @throws std::invalid_argument when the cell has this name already.\n"
    "[[nodiscard]] inline robotik::Result<View>\n"
    "create(robotik::RoboticCell& p_cell,\n"
    "       std::unique_ptr<robotik::RobotBackend> p_driver,\n"
    "       std::string const& p_id = ID)\n{\n"
    "    robotik::RobotRuntime& robot =\n"
    "        p_cell.addRobot(p_id, robotik::Urdf{ URDF });\n"
    "    ROBOTIK_TRY(configure(robot));\n"
    "    robot.connect(std::move(p_driver));\n"
    "    return view(robot.robot());\n}\n\n";

// -----------------------------------------------------------------------------
//! Refuses a namespace that would not compile, or that two robots would share.
//! @param p_robots Ids of the robots of the world.
//! @param p_from_id The name comes from the id, not from the command line.
static Result<void> checkNamespace(std::string const& p_name,
                                   std::vector<std::string> const& p_robots,
                                   std::string const& p_robot,
                                   bool p_from_id)
{
    std::string const where = "namespace '" + p_name + "': ";
    if (p_name != identifier(p_name))
    {
        return failure(where +
                       "letters, digits and _ only, and no digit first");
    }
    if (isWord(p_name))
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
    ROBOTIK_TRY_LET(fields, jointFields(robot->model, urdf));
    ROBOTIK_TRY_LET(view, viewOf(fields, *robot));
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
    // A group that names a device of the tool goes with the tool.
    std::vector<ResourceGroup> groups;
    for (ResourceGroup const& group : robot->groups)
    {
        bool const whole = std::ranges::all_of(
            group.members,
            [&](std::string const& p_member)
            {
                return std::ranges::find(
                           robot->actuators, p_member, &ActuatorDesc::name) !=
                           robot->actuators.end() ||
                       std::ranges::find(groups,
                                         p_member,
                                         &ResourceGroup::name) != groups.end();
            });
        if (whole)
        {
            groups.push_back(group);
        }
        else
        {
            source.left_out.push_back("group " + group.name);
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
    text +=
        "\n#pragma once\n\n"
        "#include \"RobotIK/Common/Result.hpp\"\n"
        "#include \"RobotIK/Robot/Axis.hpp\"\n"
        "#include \"RobotIK/Robot/RoboticCell.hpp\"\n"
        "#include \"RobotIK/Robot/RobotSetup.hpp\"\n\n"
        "#include <limits>\n"
        "#include <memory>\n"
        "#include <string>\n"
        "#include <utility>\n\n"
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
        urdf + ")urdf\";\n\n" + handles(fields) + view +
        "//! Gives the robot its posture at the start and its actuators.\n"
        "//! Call it before RoboticCell::activate; on a failure, the robot\n"
        "//! is unchanged.\n"
        "[[nodiscard]] inline robotik::Result<void>\n"
        "configure(robotik::RobotRuntime& p_robot)\n{\n"
        "    robotik::RobotSetup setup;\n" +
        joints(robot->home, robot->joint_rates);
    for (ActuatorDesc const& one : robot->actuators)
    {
        text += std::visit(WriteKind{ one.name }, one.kind);
    }
    for (ResourceGroup const& group : groups)
    {
        text += "    setup.groups.push_back({ " + jsonText(group.name) + ", " +
                names(group.members) + " });\n";
    }
    text += "    return robotik::configure(p_robot, setup);\n}\n\n" +
            std::string(CREATE) + "} // namespace robots::" + name + "\n";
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
