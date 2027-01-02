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
#include <unordered_map>
#include <utility>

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
//! Reads a URDF and removes what it looks like: the program computes where the
//! links are, it draws nothing and touches nothing.
static Result<void> loadBare(std::filesystem::path const& p_file,
                             pugi::xml_document& p_document)
{
    if (pugi::xml_parse_result const parsed =
            p_document.load_file(p_file.string().c_str());
        !parsed)
    {
        return failure("'" + p_file.string() + "': " + parsed.description());
    }
    pugi::xml_node robot = p_document.child("robot");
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
    return success();
}

// -----------------------------------------------------------------------------
//! @return True when @p p_robot has an element of this kind with this name.
static bool
hasNamed(pugi::xml_node p_robot, char const* p_kind, std::string_view p_name)
{
    return bool(p_robot.find_child(
        [&](pugi::xml_node p_node)
        {
            return std::string_view(p_node.name()) == p_kind &&
                   p_name == p_node.attribute("name").as_string();
        }));
}

// -----------------------------------------------------------------------------
//! Writes the links and the joints of a tool after those of its robot, and fixes
//! its first link on the flange.
//! @return False, and nothing changed, for a tool held by another link than its
//!   first one, or that has a name of the robot.
static bool
addTool(pugi::xml_node p_robot, pugi::xml_node p_tool, ToolMount const& p_mount)
{
    for (char const* const kind : { "link", "joint" })
    {
        for (pugi::xml_node const node : p_tool.children(kind))
        {
            std::string_view const name = node.attribute("name").as_string();
            bool const held =
                kind == std::string_view("joint") &&
                p_mount.mount ==
                    node.child("child").attribute("link").as_string();
            if (held || hasNamed(p_robot, kind, name))
            {
                return false;
            }
        }
    }
    if (!hasNamed(p_robot, "link", p_mount.flange) ||
        !hasNamed(p_tool, "link", p_mount.mount))
    {
        return false;
    }
    for (char const* const kind : { "link", "joint" })
    {
        for (pugi::xml_node const node : p_tool.children(kind))
        {
            p_robot.append_copy(node);
        }
    }
    pugi::xml_node joint = p_robot.append_child("joint");
    joint.append_attribute("name") =
        (p_mount.flange + "_to_" + p_mount.mount).c_str();
    joint.append_attribute("type") = "fixed";
    joint.append_child("parent").append_attribute("link") =
        p_mount.flange.c_str();
    joint.append_child("child").append_attribute("link") =
        p_mount.mount.c_str();
    return true;
}

// ****************************************************************************
//! The model that the program holds.
// ****************************************************************************
struct BareModel
{
    std::string urdf;               //!< Text, with the tool when it has one.
    std::vector<std::string> links; //!< Of the robot, and the tip of the tool.
    bool has_tool = false;          //!< The tool is in the text.
};

// -----------------------------------------------------------------------------
static Result<BareModel> bareModel(EntityDesc const& p_robot,
                                   EntityDesc const* p_tool,
                                   ToolMount const& p_mount)
{
    BareModel model;
    pugi::xml_document document;
    ROBOTIK_TRY(loadBare(p_robot.model, document));
    pugi::xml_node robot = document.child("robot");
    for (pugi::xml_node const link : robot.children("link"))
    {
        model.links.emplace_back(link.attribute("name").as_string());
    }
    if (p_tool != nullptr)
    {
        pugi::xml_document tool;
        ROBOTIK_TRY(loadBare(p_tool->model, tool));
        model.has_tool = addTool(robot, tool.child("robot"), p_mount);
        // The simulator knows no other link of a tool.
        if (model.has_tool && hasNamed(tool.child("robot"), "link", "tcp"))
        {
            model.links.emplace_back("tcp");
        }
    }
    std::ostringstream text;
    robot.print(text, "  ");
    model.urdf = text.str();
    return model;
}

// -----------------------------------------------------------------------------
//! The names that the generated class has for itself.
static constexpr std::string_view VIEW_NAMES[] = {
    "Joints",    "Posture", "View",  "hasReached", "hold",
    "home",      "moveTo",  "named", "poseAt",     "posture",
    "postureAt", "release", "robot", "Source",     "tool",
};

// -----------------------------------------------------------------------------
static bool isTakenByView(std::string_view p_name)
{
    return std::ranges::find(VIEW_NAMES, p_name) != std::end(VIEW_NAMES);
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
jointFields(std::vector<std::filesystem::path> const& p_models,
            std::string const& p_urdf)
{
    std::unordered_map<std::string, JointType> types;
    for (std::filesystem::path const& model : p_models)
    {
        ROBOTIK_TRY_LET(more, readJointTypes(model));
        types.merge(std::move(more));
    }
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
        while (isWord(field) || isTakenByView(field) ||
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

// -----------------------------------------------------------------------------
//! The noise of a channel: "robotik::NoiseModel<robotik::Force>{ ... }".
template <class Quantity>
static std::string noise(char const* p_type,
                         NoiseModel<Quantity> const& p_noise)
{
    return "{ " + quantity(p_type, p_noise.sigma.value()) + ", " +
           quantity(p_type, p_noise.bias.value()) + ", " +
           quantity(p_type, p_noise.resolution.value()) + ", " +
           quantity(p_type, p_noise.min.value()) + ", " +
           quantity(p_type, p_noise.max.value()) + " }";
}

// -----------------------------------------------------------------------------
static std::string pose(Pose const& p_pose)
{
    Vector3 const& p = p_pose.position;
    Quaternion const& r = p_pose.rotation;
    return "{ robotik::Vector3(" + number(p.x) + ", " + number(p.y) + ", " +
           number(p.z) + "), robotik::Quaternion(" + number(r.w) + ", " +
           number(r.x) + ", " + number(r.y) + ", " + number(r.z) + ") }";
}

// -----------------------------------------------------------------------------
//! The C++ class of a sensor.
static char const* classOf(SensorDesc::Type p_type)
{
    switch (p_type)
    {
        case SensorDesc::Type::Camera:
            return "Camera";
        case SensorDesc::Type::Imu:
            return "Imu";
        case SensorDesc::Type::Range:
            return "RangeScanner";
        case SensorDesc::Type::ForceTorque:
            return "ForceTorqueSensor";
        case SensorDesc::Type::Microphone:
            break;
    }
    return "Microphone";
}

// -----------------------------------------------------------------------------
//! The description of one sensor, field by field.
static std::string sensorText(SensorDesc const& p_sensor)
{
    std::string type;
    std::string fields;
    auto const set =
        [&fields](std::string const& p_field, std::string const& p_value)
    { fields += "        one." + p_field + " = " + p_value + ";\n"; };
    switch (p_sensor.type)
    {
        case SensorDesc::Type::Camera:
        {
            CameraDesc const& camera = p_sensor.camera;
            CameraIntrinsics const& lens = camera.intrinsics;
            type = "Camera";
            set("camera.parent", jsonText(camera.parent));
            set("camera.mount", pose(camera.mount));
            set("camera.intrinsics",
                "{ " + std::to_string(lens.width) + "U, " +
                    std::to_string(lens.height) + "U, " + number(lens.fx) +
                    ", " + number(lens.fy) + ", " + number(lens.cx) + ", " +
                    number(lens.cy) + " }");
            set("camera.frequency",
                quantity("Frequency", camera.frequency.value()));
            set("camera.depth", camera.depth ? "true" : "false");
            set("camera.noise", number(camera.noise));
            break;
        }
        case SensorDesc::Type::Imu:
        {
            ImuDesc const& imu = p_sensor.imu;
            type = "Imu";
            set("imu.parent", jsonText(imu.parent));
            set("imu.mount", pose(imu.mount));
            set("imu.frequency", quantity("Frequency", imu.frequency.value()));
            set("imu.latency", quantity("Seconds", imu.latency.value()));
            set("imu.accelerometer",
                noise("LinearAcceleration", imu.accelerometer));
            set("imu.gyroscope", noise("AngularVelocity", imu.gyroscope));
            break;
        }
        case SensorDesc::Type::Range:
        {
            RangeScannerDesc const& range = p_sensor.range;
            type = "Range";
            set("range.parent", jsonText(range.parent));
            set("range.mount", pose(range.mount));
            set("range.beams", std::to_string(range.beams) + "U");
            set("range.field_of_view",
                quantity("Radians", range.field_of_view.value()));
            set("range.max_range", quantity("Length", range.max_range.value()));
            set("range.frequency",
                quantity("Frequency", range.frequency.value()));
            set("range.latency", quantity("Seconds", range.latency.value()));
            set("range.noise", noise("Length", range.noise));
            break;
        }
        case SensorDesc::Type::ForceTorque:
        {
            ForceTorqueDesc const& wrist = p_sensor.force_torque;
            type = "ForceTorque";
            set("force_torque.link", jsonText(wrist.link));
            set("force_torque.frequency",
                quantity("Frequency", wrist.frequency.value()));
            set("force_torque.latency",
                quantity("Seconds", wrist.latency.value()));
            set("force_torque.force", noise("Force", wrist.force));
            set("force_torque.torque", noise("Torque", wrist.torque));
            break;
        }
        case SensorDesc::Type::Microphone:
            type = "Microphone";
            set("microphone.range",
                quantity("Length", p_sensor.microphone.range.value()));
            break;
    }
    return "    {\n        robotik::SensorDesc one;\n        one.name = " +
           jsonText(p_sensor.name) +
           ";\n        one.type = robotik::SensorDesc::Type::" + type + ";\n" +
           fields + "        setup.sensors.push_back(std::move(one));\n    }\n";
}

// -----------------------------------------------------------------------------
//! The function that gives the motors: the driver needs them before the robot is
//! made.
static std::string hardwareText(HardwareProfile const& p_profile)
{
    std::string motors;
    for (HardwareProfile::Motor const& motor : p_profile.motors)
    {
        motors += "    profile.motors.push_back(\n        { " +
                  jsonText(motor.joint) + ", " + std::to_string(motor.id) +
                  ", " + number(motor.ratio) + ", " +
                  (motor.reversed ? "true" : "false") + " });\n";
    }
    return "//! The motors of the robot, and what its machine must have. Give "
           "them\n"
           "//! to your driver; configure gives them to the robot.\n"
           "[[nodiscard]] inline robotik::HardwareProfile hardware()\n{\n"
           "    robotik::HardwareProfile profile;\n" +
           motors + "    profile.revision = " + jsonText(p_profile.revision) +
           ";\n    profile.needs_serial = " +
           (p_profile.needs_serial ? "true" : "false") +
           ";\n    profile.needs_calibration = " +
           (p_profile.needs_calibration ? "true" : "false") +
           ";\n    profile.needs_motors = " +
           (p_profile.needs_motors ? "true" : "false") +
           ";\n    return profile;\n}\n\n";
}

// -----------------------------------------------------------------------------
//! The posture of the robot, one field per joint, with its unit.
static std::string postureText(std::vector<JointField> const& p_fields)
{
    std::string members;
    std::string names;
    for (JointField const& one : p_fields)
    {
        members += std::string("    robotik::") +
                   (one.slides ? "Length " : "Radians ") + one.field + "{};\n";
        names += "        posture.set(" + jsonText(one.joint) + ", " +
                 one.field + ");\n";
    }
    return "//! A position of the whole robot, one field per joint (see\n"
           "//! View::posture and View::moveTo).\n"
           "struct Posture\n{\n" +
           members +
           "\n    //! @return The same by the names of the joints, for the "
           "functions\n"
           "    //!   and the skills that take any robot. It allocates.\n"
           "    [[nodiscard]] robotik::JointPosture named() const\n    {\n"
           "        robotik::JointPosture posture;\n" +
           names + "        return posture;\n    }\n};\n\n";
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
    if (isTakenByView(p_alias) ||
        std::ranges::find(p_taken, p_alias) != p_taken.end())
    {
        return failure(where + "a part of the robot has this name already");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! The methods that read or command all the joints.
static std::string wholeBody(std::vector<JointField> const& p_fields)
{
    std::string read;
    std::string home;
    std::string move;
    std::string free;
    std::string ids;
    std::string positions;
    std::string solved;
    for (JointField const& one : p_fields)
    {
        ids += "            m_joints." + one.field + ".id(),\n";
        positions += "            p_posture." + one.field + ".value(),\n";
        solved += "        found." + one.field + " = decltype(found." +
                  one.field + ")(\n            (*solution)[m_joints." +
                  one.field + ".id()]);\n";
        read +=
            "        now." + one.field + " = " + one.field + "().position();\n";
        home += "        rest." + one.field +
                " = m_robot->joints().home(m_joints." + one.field + ");\n";
        move +=
            "        " + one.field + "().moveTo(p_goal." + one.field + ");\n";
        free += "        " + one.field + "().release();\n";
    }
    std::string const goal = p_fields.empty() ? "" : " p_goal";
    std::string const size = std::to_string(p_fields.size());
    std::string const predict =
        p_fields.empty()
            ? ""
            : "    //! Predicts where a link would be with the joints at a "
              "posture. Nothing\n"
              "    //! moves and nothing is allocated.\n"
              "    //! @return The pose in the base of the robot.\n"
              "    [[nodiscard]] robotik::Pose\n"
              "    poseAt(robotik::Frame const& p_link, Posture const& "
              "p_posture) const\n    {\n"
              "        std::array<robotik::JointId, " +
                  size + "> const ids{\n" + ids +
                  "        };\n"
                  "        std::array<double, " +
                  size + "> const positions{\n" + positions +
                  "        };\n"
                  "        return m_robot->framePose(p_link.link(), ids, "
                  "positions);\n    }\n"
                  "    //! The opposite of poseAt: finds a posture that puts a "
                  "link at a pose\n"
                  "    //! (inverse kinematics). Nothing moves. Not for a "
                  "control "
                  "loop: it allocates.\n"
                  "    //! @param p_link The link, e.g. tool().\n"
                  "    //! @param p_pose Where it must be, in the base of the "
                  "robot.\n"
                  "    //! @param p_near Where the search starts: the answer "
                  "has a similar shape.\n"
                  "    //! @param p_goal Position for the point only, the "
                  "orientation being free.\n"
                  "    //! @return Empty when no posture is found.\n"
                  "    [[nodiscard]] std::optional<Posture>\n"
                  "    postureAt(robotik::Frame const& p_link,\n"
                  "              robotik::Pose const& p_pose,\n"
                  "              Posture const& p_near,\n"
                  "              robotik::IkGoal p_goal = "
                  "robotik::IkGoal::Whole) const\n    {\n"
                  "        auto const solution = m_robot->inverseKinematics(\n"
                  "            p_link.link(), p_pose, p_near.named(), "
                  "p_goal);\n"
                  "        if (!solution)\n        {\n"
                  "            return std::nullopt;\n        }\n"
                  "        Posture found;\n" +
                  solved + "        return found;\n    }\n";
    return "    //! @return Where all the joints are now.\n"
           "    [[nodiscard]] Posture posture() const\n    {\n"
           "        Posture now;\n" +
           read +
           "        return now;\n    }\n"
           "    //! @return The home of all the joints.\n"
           "    [[nodiscard]] Posture home() const\n    {\n"
           "        Posture rest;\n" +
           home + "        return rest;\n    }\n" + predict +
           "    //! Gives all the joints their target at once.\n"
           "    void moveTo(Posture const&" +
           goal + ") const\n    {\n" + move +
           "    }\n"
           "    //! Every joint stays where it is now.\n"
           "    void hold() const\n    {\n"
           "        m_robot->joints().hold();\n    }\n"
           "    //! Every joint becomes free: a person can move the robot, and "
           "a\n"
           "    //! loaded joint falls.\n"
           "    void release() const\n    {\n" +
           free +
           "    }\n"
           "    //! @return True when every joint is at its target, and slow.\n"
           "    [[nodiscard]] bool\n"
           "    hasReached(robotik::JointTolerance const& p_error = {}) const\n"
           "    {\n"
           "        robotik::JointSet const& joints = m_robot->joints();\n"
           "        for (robotik::JointId id = 0; id < joints.countJoints(); "
           "++id)\n"
           "        {\n"
           "            if (!joints.hasReached(id, p_error))\n"
           "            {\n                return false;\n            }\n"
           "        }\n        return true;\n    }\n";
}

// ****************************************************************************
//! What the class has, as it is written part by part.
// ****************************************************************************
struct ViewText
{
    std::string methods;            //!< Public part.
    std::string members;            //!< Private part.
    std::string search;             //!< Body of view().
    std::vector<std::string> taken; //!< Names of the methods.

    // -------------------------------------------------------------------------
    //! @return A name that no other part has.
    std::string nameOf(std::string const& p_id)
    {
        std::string name = identifier(p_id);
        while (isWord(name) || isTakenByView(name) ||
               std::ranges::find(taken, name) != taken.end())
        {
            name += '_';
        }
        taken.push_back(name);
        return name;
    }

    // -------------------------------------------------------------------------
    //! A part found by its name, kept by a pointer.
    void addDevice(char const* p_kind,
                   std::string const& p_name,
                   std::string const& p_class,
                   char const* p_const)
    {
        std::string const name = nameOf(p_name);
        std::string const type = "robotik::" + p_class + p_const;
        std::string const kind = p_kind;
        methods += "    //! " + kind + " " + jsonText(p_name) +
                   ".\n"
                   "    [[nodiscard]] " +
                   type + "& " + name + "() const\n    {\n        return *m_" +
                   name + ";\n    }\n";
        members += "    " + type + "* m_" + name + " = nullptr;\n";
        search += "    made.m_" + name + " =\n        p_robot.find" +
                  (kind == "Sensor" ? "Sensor" : "Actuator") +
                  "<robotik::" + p_class + ">(" + jsonText(p_name) + ");\n" +
                  "    if (made.m_" + name +
                  " == nullptr)\n    {\n"
                  "        missing += \" " +
                  (kind == "Sensor" ? "sensor '" : "actuator '") + p_name +
                  "'\";\n    }\n";
    }
};

// -----------------------------------------------------------------------------
//! The class that gives each part of the robot by its name, and the function that
//! makes it.
//! @param p_robot The robot, with the devices of its tool.
static Result<std::string> viewOf(std::vector<JointField> const& p_fields,
                                  std::vector<std::string> const& p_links,
                                  EntityDesc const& p_robot)
{
    ViewText view;
    auto const axis = [&view](std::string const& p_name, JointField const& p_of)
    {
        view.methods +=
            std::string("    [[nodiscard]] robotik::Axis<robotik::") +
            (p_of.slides ? "Length" : "Radians") + "> " + p_name +
            "() const\n    {\n        return { "
            "m_robot->joints(), m_joints." +
            p_of.field + " };\n    }\n";
    };
    for (JointField const& one : p_fields)
    {
        axis(one.field, one);
        view.taken.push_back(one.field);
    }
    for (ActuatorDesc const& one : p_robot.actuators)
    {
        view.addDevice(
            "Actuator", one.name, std::visit(ClassOf{}, one.kind), "");
    }
    for (SensorDesc const& one : p_robot.sensors)
    {
        view.addDevice("Sensor", one.name, classOf(one.type), " const");
    }
    // The links come last: a joint and its link often have one name, and a
    // program commands the joint.
    for (std::string const& link : p_links)
    {
        std::string const name = view.nameOf(link);
        view.methods += "    //! Link " + jsonText(link) +
                        ".\n"
                        "    [[nodiscard]] robotik::Frame " +
                        name +
                        "() const\n    {\n        return { *m_robot, m_" +
                        name + " };\n    }\n";
        view.members += "    robotik::LinkRef m_" + name + ";\n";
        view.search += "    if (auto const found = p_robot.findLink(" +
                       jsonText(link) + "))\n    {\n        made.m_" + name +
                       " = *found;\n    }\n    else\n    {\n"
                       "        missing += \" link '" +
                       link + "'\";\n    }\n";
    }
    for (auto const& [alias, joint] : p_robot.aliases)
    {
        ROBOTIK_TRY(checkAlias(alias, view.taken));
        view.taken.push_back(alias);
        auto const found =
            std::ranges::find(p_fields, joint, &JointField::joint);
        if (found != p_fields.end())
        {
            view.methods +=
                "    //! Another name of " + jsonText(joint) + ".\n";
            axis(alias, *found);
        }
    }
    return "//! The robot by the names of its parts: a method for each joint, "
           "each\n"
           "//! device and each link. It holds no data of the robot, which "
           "must\n"
           "//! live longer. Nothing is searched after view().\n"
           "class View\n{\n"
           "    // The only function that fills it.\n"
           "    friend robotik::Result<View> view(robotik::Robot& p_robot);\n\n"
           "public:\n\n"
           "    //! Where this class comes from, for robotik::simulate.\n"
           "    struct Source\n    {\n"
           "        static char const* model()\n        {\n"
           "            return MODEL;\n        }\n"
           "        static robotik::Result<void>\n"
           "        configure(robotik::RobotRuntime& p_robot);\n"
           "        static robotik::Result<View> view(robotik::Robot& "
           "p_robot);\n    };\n\n" +
           wholeBody(p_fields) + view.methods +
           "    //! The link that works: the tip of the tool, or the last "
           "one.\n"
           "    [[nodiscard]] robotik::Frame tool() const\n    {\n"
           "        return { *m_robot, m_tool };\n    }\n"
           "    //! For what has no name here: kinematics, resources.\n"
           "    [[nodiscard]] robotik::Robot& robot() const\n    {\n"
           "        return *m_robot;\n    }\n\n"
           "private:\n\n"
           "    View(robotik::Robot& p_robot, Joints const& p_joints)\n"
           "        : m_robot(&p_robot), m_joints(p_joints)\n    {\n    }\n\n"
           "    robotik::Robot* m_robot;\n"
           "    Joints m_joints;\n"
           "    robotik::LinkRef m_tool;\n" +
           view.members +
           "};\n\n"
           "//! Finds all the parts, once, before the robot moves.\n"
           "//! @param p_robot A real or a simulated robot, with its devices.\n"
           "//! @return The view, or what this robot does not have.\n"
           "[[nodiscard]] inline robotik::Result<View>\n"
           "view(robotik::Robot& p_robot)\n{\n"
           "    ROBOTIK_TRY_LET(joints, bind(p_robot.joints()));\n"
           "    View made(p_robot, joints);\n"
           "    made.m_tool = p_robot.findLink(p_robot.tool())\n"
           "                      .value_or(robotik::LinkRef{});\n" +
           "    std::string missing;\n" + view.search +
           "    if (!missing.empty())\n    {\n"
           "        return robotik::failure(\"robot '\" + p_robot.id() +\n"
           "                                \"' has no\" + missing +\n"
           "                                \": call configure first\");\n"
           "    }\n    return made;\n}\n\n";
}

// -----------------------------------------------------------------------------
//! The function that makes the robot of a program without simulator.
static constexpr char const* CREATE =
    "//! Adds the robot to a cell: its model, its posture, its actuators and "
    "its\n"
    "//! driver. Then call RoboticCell::activate: nothing has power before.\n"
    "//! @param p_driver What moves the motors.\n"
    "//! @param p_id Its name in the cell, for two robots of this kind.\n"
    "//! @return The robot by the names of its parts, or why it cannot be "
    "made:\n"
    "//!   the cell has then no robot more.\n"
    "//! @throws std::invalid_argument when the cell has this name already.\n"
    "[[nodiscard]] inline robotik::Result<View>\n"
    "create(robotik::RoboticCell& p_cell,\n"
    "       std::unique_ptr<robotik::RobotBackend> p_driver,\n"
    "       std::string const& p_id = ID)\n{\n"
    "    if (p_driver == nullptr)\n    {\n"
    "        return robotik::failure(\"create: there is no driver\");\n    }\n"
    "    // All the checks on a robot of trial: the cell takes none that "
    "fails.\n"
    "    robotik::RobotRuntime trial(robotik::Urdf{ URDF });\n"
    "    ROBOTIK_TRY(configure(trial));\n"
    "    ROBOTIK_TRY(view(trial.robot()));\n"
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
//! Everything that the program needs to know of one robot, in a namespace.
//! @param p_space The namespace, e.g. @c robots::arm.
static Result<RobotSource> robotBody(CellDesc const& p_world,
                                     EntityDesc const& p_robot,
                                     std::string const& p_space)
{
    EntityDesc const* tool = nullptr;
    for (EntityDesc const& entity : p_world.entities)
    {
        if (entity.type == EntityDesc::Type::Tool && entity.attach &&
            entity.attach->parent == p_robot.id)
        {
            tool = &entity;
        }
    }
    ROBOTIK_TRY_LET(model,
                    bareModel(p_robot, tool, toolMountOf(p_world, p_robot.id)));
    RobotSource source;
    source.files = p_robot.files;
    // The robot of the program: its devices and those of its tool.
    EntityDesc whole = p_robot;
    std::vector<std::filesystem::path> models{ p_robot.model };
    if (tool != nullptr && model.has_tool)
    {
        whole.actuators.insert(whole.actuators.end(),
                               tool->actuators.begin(),
                               tool->actuators.end());
        whole.sensors.insert(
            whole.sensors.end(), tool->sensors.begin(), tool->sensors.end());
        source.files.insert(
            source.files.end(), tool->files.begin(), tool->files.end());
        models.push_back(tool->model);
    }
    else if (tool != nullptr)
    {
        source.left_out.push_back("tool " + tool->id);
    }
    // A sensor on a link that the model of the program does not have.
    std::erase_if(whole.sensors,
                  [&](SensorDesc const& p_sensor)
                  {
                      std::string const link = linkOf(p_sensor);
                      bool const unknown =
                          !link.empty() &&
                          model.urdf.find("<link name=\"" + link + "\"") ==
                              std::string::npos;
                      if (unknown)
                      {
                          source.left_out.push_back("sensor " + p_sensor.name);
                      }
                      return unknown;
                  });
    ROBOTIK_TRY_LET(fields, jointFields(models, model.urdf));
    ROBOTIK_TRY_LET(view, viewOf(fields, model.links, whole));
    // A group that names a device of the tool goes with the tool.
    std::vector<ResourceGroup> groups;
    for (ResourceGroup const& group : p_robot.groups)
    {
        bool const complete = std::ranges::all_of(
            group.members,
            [&](std::string const& p_member)
            {
                return std::ranges::find(
                           whole.actuators, p_member, &ActuatorDesc::name) !=
                           whole.actuators.end() ||
                       std::ranges::find(groups,
                                         p_member,
                                         &ResourceGroup::name) != groups.end();
            });
        if (complete)
        {
            groups.push_back(group);
        }
        else
        {
            source.left_out.push_back("group " + group.name);
        }
    }
    std::string& text = source.text;
    text = "namespace " + p_space +
           "\n{\n\n"
           "//! Id of the robot in its world file.\n"
           "inline constexpr char const* ID = " +
           jsonText(p_robot.id) +
           ";\n"
           "//! Its robot model, as the world names it.\n"
           "inline constexpr char const* MODEL = " +
           jsonText(p_robot.model_ref) +
           ";\n"
           "//! The links and the joints of this model, without its shapes.\n"
           "inline constexpr char const* URDF = R\"urdf(" +
           model.urdf + ")urdf\";\n\n" + handles(fields) + postureText(fields) +
           view + hardwareText(whole.hardware) +
           "//! Gives the robot its posture at the start, its actuators, its "
           "sensors\n"
           "//! and its hardware profile.\n"
           "//! Call it before RoboticCell::activate; on a failure, the robot\n"
           "//! is unchanged.\n"
           "[[nodiscard]] inline robotik::Result<void>\n"
           "configure(robotik::RobotRuntime& p_robot)\n{\n"
           "    robotik::RobotSetup setup;\n" +
           joints(p_robot.home, p_robot.joint_rates);
    for (ActuatorDesc const& one : whole.actuators)
    {
        text += std::visit(WriteKind{ one.name }, one.kind);
    }
    for (SensorDesc const& one : whole.sensors)
    {
        text += sensorText(one);
    }
    text += "    setup.hardware = hardware();\n";
    for (ResourceGroup const& group : groups)
    {
        text += "    setup.groups.push_back({ " + jsonText(group.name) + ", " +
                names(group.members) + " });\n";
    }
    text += "    return robotik::configure(p_robot, setup);\n}\n\n" +
            std::string(CREATE) +
            "inline robotik::Result<void>\n"
            "View::Source::configure(robotik::RobotRuntime& p_robot)\n{\n"
            "    return ::" +
            p_space +
            "::configure(p_robot);\n}\n\n"
            "inline robotik::Result<View>\n"
            "View::Source::view(robotik::Robot& p_robot)\n{\n"
            "    return ::" +
            p_space + "::view(p_robot);\n}\n\n} // namespace " + p_space + "\n";
    return source;
}

// -----------------------------------------------------------------------------
//! The first lines of a header, up to its includes.
static std::string heading(std::string_view p_origin,
                           std::vector<std::string> const& p_left_out)
{
    std::string text = "// Generated by robotik-gen from " +
                       std::string(p_origin) +
                       ". Do not edit: change that file.\n";
    if (!p_left_out.empty())
    {
        text += "// Not in this file, add it yourself: " +
                joined(p_left_out, ", ") + ".\n";
    }
    return text + "\n#pragma once\n\n"
                  "#include \"RobotIK/Common/Result.hpp\"\n"
                  "#include \"RobotIK/Robot/Axis.hpp\"\n"
                  "#include \"RobotIK/Robot/Frame.hpp\"\n"
                  "#include \"RobotIK/Robot/RoboticCell.hpp\"\n"
                  "#include \"RobotIK/Robot/RobotSetup.hpp\"\n\n"
                  "#include <array>\n"
                  "#include <limits>\n"
                  "#include <memory>\n"
                  "#include <optional>\n"
                  "#include <string>\n"
                  "#include <utility>\n\n";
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
    ROBOTIK_TRY_LET(source, robotBody(p_world, *robot, "robots::" + name));
    source.text = heading(p_origin, source.left_out) + source.text;
    return source;
}

//! The names that the namespace of a cell has for itself.
static constexpr std::string_view CELL_NAMES[] = {
    "Drivers", "ID", "Source", "View", "WORLD", "create", "objects", "view",
};

// -----------------------------------------------------------------------------
//! A part of a cell, as a name that no other part has.
static Result<std::string> nameInCell(std::string const& p_id,
                                      std::vector<std::string>& p_taken)
{
    std::string name = identifier(p_id);
    if (isWord(name) ||
        std::ranges::find(CELL_NAMES, name) != std::end(CELL_NAMES) ||
        std::ranges::find(p_taken, name) != p_taken.end())
    {
        return failure(
            "'" + p_id + "' gives the name '" + name +
            "', which is taken or is a word of C++: give another id");
    }
    p_taken.push_back(name);
    return name;
}

// -----------------------------------------------------------------------------
//! The devices fixed to the cell, given to @c RoboticCell::devices.
static std::string cellDevices(CellDesc const& p_world)
{
    if (p_world.sensors.empty() && p_world.actuators.empty())
    {
        return {};
    }
    std::string text = "    robotik::RobotSetup setup;\n";
    for (ActuatorDesc const& one : p_world.actuators)
    {
        text += std::visit(WriteKind{ one.name }, one.kind);
    }
    for (SensorDesc const& one : p_world.sensors)
    {
        text += sensorText(one);
    }
    return text +
           "    ROBOTIK_TRY(robotik::configure(p_cell.devices(), setup));\n";
}

// ****************************************************************************
//! What the robots of a cell add to its text, one after the other.
// ****************************************************************************
struct CellText
{
    std::string bodies;  //!< One namespace per robot.
    std::string drivers; //!< Fields of Drivers.
    std::string fields;  //!< Fields of View.
    std::string search;  //!< Body of view().
    std::string answer;  //!< What view() returns.
    std::string check;   //!< Of the drivers.
    std::string make;    //!< Body of create().
    std::string place;   //!< Its end: the poses, a robot on a robot.

    // -------------------------------------------------------------------------
    void add(EntityDesc const& p_robot,
             std::string const& p_name,
             std::string const& p_space)
    {
        std::string const id = jsonText(p_robot.id);
        std::string const space = "::" + p_space + "::" + p_name;
        drivers +=
            "    std::unique_ptr<robotik::RobotBackend> " + p_name + ";\n";
        fields += "    //! Robot " + id + ".\n    " + space + "::View " +
                  p_name + ";\n";
        search += "    robotik::RobotRuntime* const " + p_name +
                  "_robot =\n        p_cell.findRuntime(" + id +
                  ");\n"
                  "    if (" +
                  p_name +
                  "_robot == nullptr)\n    {\n"
                  "        return robotik::failure(\"the cell has no robot '" +
                  p_robot.id +
                  "'\");\n    }\n"
                  "    ROBOTIK_TRY_LET(" +
                  p_name + "_view, " + space + "::view(" + p_name +
                  "_robot->robot()));\n";
        answer += "        ." + p_name + " = " + p_name + "_view,\n";
        check += "    if (p_drivers." + p_name +
                 " == nullptr)\n    {\n"
                 "        return robotik::failure(\"robot '" +
                 p_robot.id + "' has no driver\");\n    }\n";
        make += "    ROBOTIK_TRY(" + space +
                "::create(\n        p_cell, "
                "std::move(p_drivers." +
                p_name + "), " + id + "));\n";
        if (p_robot.attach)
        {
            place += "    p_cell.mount(p_cell.requireRuntime(" + id +
                     "),\n                 p_cell.requireRuntime(" +
                     jsonText(p_robot.attach->parent) +
                     "),\n                 " +
                     jsonText(p_robot.attach->parent_frame) +
                     ",\n                 robotik::Pose" +
                     pose(p_robot.attach->transform) + ");\n";
        }
        else
        {
            place += "    p_cell.requireRuntime(" + id +
                     ").setStartPose(\n        robotik::Pose" +
                     pose(p_robot.pose) + ");\n";
        }
    }
};

// -----------------------------------------------------------------------------
Result<RobotSource> writeCellSource(CellDesc const& p_world,
                                    std::string_view p_path,
                                    std::string_view p_namespace)
{
    std::string const name =
        p_namespace.empty() ? identifier(p_world.id) : std::string(p_namespace);
    ROBOTIK_TRY(checkNamespace(name, {}, {}, false));
    std::string const space = "cells::" + name;
    RobotSource source;
    CellText cell;
    std::string objects;
    std::vector<std::string> taken;
    std::vector<std::string> taken_objects;
    for (EntityDesc const& entity : p_world.entities)
    {
        if (entity.type == EntityDesc::Type::Tool)
        {
            continue; // It goes with its robot, or that one says it is left out.
        }
        if (entity.type != EntityDesc::Type::Robot)
        {
            ROBOTIK_TRY_LET(object, nameInCell(entity.id, taken_objects));
            objects += "inline constexpr char const* " + object + " = " +
                       jsonText(entity.id) + ";\n";
            continue;
        }
        ROBOTIK_TRY_LET(one, nameInCell(entity.id, taken));
        ROBOTIK_TRY_LET(robot,
                        within("robot '" + entity.id + "'",
                               robotBody(p_world, entity, space + "::" + one)));
        cell.bodies += robot.text + "\n";
        cell.add(entity, one, space);
        for (std::string const& part : robot.left_out)
        {
            source.left_out.push_back(entity.id + ": " + part);
        }
        source.files.insert(
            source.files.end(), robot.files.begin(), robot.files.end());
    }
    if (taken.empty())
    {
        return failure("the world has no robot");
    }
    for (ResourceGroup const& group : p_world.groups)
    {
        source.left_out.push_back("group " + group.name + " of the cell");
    }
    if (!objects.empty())
    {
        objects =
            "//! The ids of the objects of the world, for a simulation: a "
            "wrong name does\n"
            "//! not compile.\n"
            "namespace objects\n{\n" +
            objects + "} // namespace objects\n\n";
    }
    std::string const file(
        p_path.substr(p_path.find_last_of("/\\") + 1U)); // npos + 1 is 0
    source.text =
        heading(file, source.left_out) + cell.bodies + "namespace " + space +
        "\n{\n\n"
        "//! Id of the world.\n"
        "inline constexpr char const* ID = " +
        jsonText(p_world.id) +
        ";\n"
        "//! Its file, as robotik-gen received it: a simulation reads it "
        "again, "
        "for the\n"
        "//! objects and the physics.\n"
        "inline constexpr char const* WORLD = " +
        jsonText(std::string(p_path)) + ";\n\n" + objects +
        "//! What moves the motors of each robot.\n"
        "struct Drivers\n{\n" +
        cell.drivers +
        "};\n\n"
        "//! The cell by the names of its robots. It holds no data of the "
        "cell, "
        "which\n"
        "//! must live longer.\n"
        "struct View\n{\n"
        "    //! Where this structure comes from, for robotik::simulate.\n"
        "    struct Source\n    {\n"
        "        static char const* world()\n        {\n"
        "            return WORLD;\n        }\n"
        "        static robotik::Result<View> view(robotik::RoboticCell& "
        "p_cell);\n"
        "    };\n\n" +
        cell.fields +
        "};\n\n"
        "//! Finds all the parts of all the robots, once, before they move.\n"
        "//! @return The view, or what this cell does not have.\n"
        "[[nodiscard]] inline robotik::Result<View>\n"
        "view(robotik::RoboticCell& p_cell)\n{\n" +
        cell.search + "    return View{\n" + cell.answer +
        "    };\n}\n\n"
        "//! Makes the robots of the cell, puts each one at its place, and "
        "adds "
        "the\n"
        "//! devices of the cell. Then call RoboticCell::activate: nothing has "
        "power\n"
        "//! before. On a failure, the cell may have some of the robots: do "
        "not "
        "use it.\n"
        "//! @param p_cell An empty cell.\n"
        "//! @param p_drivers One per robot.\n"
        "//! @return The cell by the names of its robots, or why it cannot be "
        "made.\n"
        "[[nodiscard]] inline robotik::Result<View>\n"
        "create(robotik::RoboticCell& p_cell, Drivers p_drivers)\n{\n" +
        cell.check + cell.make + cell.place + cellDevices(p_world) +
        "    return view(p_cell);\n}\n\n"
        "inline robotik::Result<View>\n"
        "View::Source::view(robotik::RoboticCell& p_cell)\n{\n"
        "    return ::" +
        space + "::view(p_cell);\n}\n\n} // namespace " + space + "\n";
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
