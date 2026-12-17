// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotRuntime.hpp"

#include "RobotIK/Robot/Kinematics.hpp"

// pugixml in its header-only mode: its functions are inline here, so the
// runtime links without the copy that Compages World compiles (the
// real-time core has no Compages World, see ROADMAP-TEMPS-REEL.md, P1).
// Its namespace gets another name: librobotik-rt does not export a second
// pugi, which the dynamic linker could mix with the one of Compages World.
#define PUGIXML_HEADER_ONLY
#define pugi robotik_rt_pugixml
#include <pugixml.hpp>
#undef pugi
namespace pugi = robotik_rt_pugixml;

#include <algorithm>
#include <cmath>
#include <limits>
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
//! Read the robot name, joints and links from its model file.
static Result<UrdfRobot> parseUrdf(std::filesystem::path const& p_urdf)
{
    pugi::xml_document document;
    pugi::xml_parse_result const parsed =
        document.load_file(p_urdf.string().c_str());
    if (!parsed)
    {
        return failure("Failed to parse URDF '" + p_urdf.string() +
                       "': " + parsed.description());
    }
    pugi::xml_node const robot = document.child("robot");
    UrdfRobot result{ robot.attribute("name").as_string(), {}, {} };
    for (pugi::xml_node node : robot.children("link"))
    {
        result.links.emplace_back(node.attribute("name").as_string());
    }
    for (pugi::xml_node node : robot.children("joint"))
    {
        UrdfJoint joint{ node.attribute("name").as_string(),
                         node.attribute("type").as_string(),
                         node.child("child").attribute("link").as_string(),
                         std::nullopt,
                         std::nullopt,
                         0.0 };
        if (pugi::xml_node const limit = node.child("limit"))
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
//! Same as @ref parseUrdf, for the constructor: a file that cannot be read
//! throws.
static UrdfRobot readUrdf(std::filesystem::path const& p_urdf)
{
    Result<UrdfRobot> parsed = parseUrdf(p_urdf);
    if (!parsed)
    {
        throw std::runtime_error(parsed.error());
    }
    return std::move(parsed.value());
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
    UrdfRobot urdf;
    ROBOTIK_TRY_ASSIGN(urdf, parseUrdf(p_urdf));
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
    double const lower = continuous ? -infinity
                                    : p_joint.lower.value_or(-infinity);
    double const upper = continuous ? infinity
                                    : p_joint.upper.value_or(infinity);
    double const velocity = p_joint.velocity > 0.0 ? p_joint.velocity
                                                   : infinity;
    if (p_joint.type == "prismatic")
    {
        (void)p_joints.add(
            p_joint.name,
            PrismaticLimits{ .lower = Length(lower),
                             .upper = Length(upper),
                             .velocity = LinearVelocity(velocity),
                             .effort = Force(infinity) });
        return;
    }
    (void)p_joints.add(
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
    : m_robot(p_urdf, p_tool, std::move(p_resources)), m_tool(p_tool)
{
    UrdfRobot const urdf = readUrdf(p_urdf);
    Robot::Model model;
    model.name = urdf.name;
    model.urdf = p_urdf;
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
            if (!hasLink(p_chain, joint.child))
            {
                throw std::runtime_error("URDF has no link '" + joint.child +
                                         "' for joint '" + joint.name + "'");
            }
            addJoint(m_robot.m_joints, joint);
            model.joints.push_back(joint.name);
            model.links.push_back(joint.child);
            model.q_indices.push_back(kinematics.getQIndex(joint.name));
            model.v_indices.push_back(kinematics.getVIndex(joint.name));
            if (p_frames)
            {
                model.tool = joint.child;
            }
        }
    };
    adopt(urdf, true);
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
    if (hasTool(p_tool))
    {
        UrdfRobot const tool = readUrdf(p_tool.urdf);
        if (hasLink(urdf, "tcp") || hasLink(tool, "tcp"))
        {
            model.tool = "tcp";
        }
        adopt(tool, false);
    }
    m_robot.m_model = std::move(model);
    m_robot.updateKinematics();
}

RobotRuntime::~RobotRuntime() = default;

// -----------------------------------------------------------------------------
Pose RobotRuntime::getTrueWorldPose(LinkRef const& p_link) const
{
    return m_robot.poseFrom(m_true_base, p_link);
}

// -----------------------------------------------------------------------------
Pose RobotRuntime::requireTrueWorldPose(std::string const& p_frame) const
{
    return p_frame.empty()
               ? m_true_base.pose
               : m_true_base.pose * m_robot.requireFramePose(p_frame);
}

// -----------------------------------------------------------------------------
//! The joint loops of a joint set, for @ref RobotIo::control.
static void controlJoints(void* p_joints, Seconds p_dt)
{
    static_cast<JointSet*>(p_joints)->control(p_dt);
}

// -----------------------------------------------------------------------------
void RobotRuntime::requireConfigured(char const* p_what) const
{
    if (m_stage != Stage::CONFIGURED)
    {
        throw std::logic_error(std::string("RobotRuntime::") + p_what +
                               ": the devices of robot '" + m_robot.m_id +
                               "' are fixed once it is prepared");
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::prepare()
{
    if (m_stage != Stage::CONFIGURED)
    {
        return;
    }
    // A lost link fails every actuator at most once: no growth in the cycle.
    m_health_failed.reserve(m_robot.m_actuators.countDevices());
    m_motion_meter.reserve(m_robot.m_joints.countJoints());
    // The sensors find their links now: a sample searches no name.
    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        m_robot.m_sensors[i].prepare(*this);
    }
    m_stage = Stage::PREPARED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::activate()
{
    prepare();
    m_stage = Stage::ACTIVE;
}

// -----------------------------------------------------------------------------
void RobotRuntime::deactivate()
{
    if (m_stage != Stage::ACTIVE)
    {
        return;
    }
    WriterScope const safety(*m_robot.m_resources, SAFETY);
    for (std::size_t i = 0; i < m_robot.m_actuators.countDevices(); ++i)
    {
        m_robot.m_actuators[i].disable(m_robot);
    }
    m_stage = Stage::PREPARED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::cleanup()
{
    if (m_stage == Stage::ACTIVE)
    {
        throw std::logic_error("RobotRuntime::cleanup: deactivate robot '" +
                               m_robot.m_id + "' first");
    }
    std::vector<ResourceId>().swap(m_health_failed);
    m_stage = Stage::CONFIGURED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::connect(std::unique_ptr<RobotBackend> p_backend)
{
    requireConfigured("connect");
    m_backend = std::move(p_backend);
    m_physics = dynamic_cast<PhysicsWorld*>(m_backend.get());
    m_io.reset();
    if (m_backend)
    {
        // The joints are loaded: their arrays keep their place from now on.
        JointSet& joints = m_robot.m_joints;
        m_io.emplace(RobotIo::Joints{ joints.m_names,
                                      joints.m_types,
                                      joints.m_modes,
                                      joints.m_targets,
                                      joints.m_efforts,
                                      joints.m_positions,
                                      joints.m_velocities,
                                      joints.m_mass_matrix,
                                      joints.m_biases },
                     m_true_base,
                     &controlJoints,
                     &joints);
        m_backend->attach(*m_io);
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::takeMeasuredBase()
{
    if (m_io && m_io->takeBaseMeasured())
    {
        measureBase(m_true_base);
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::hold(JointPosture const& p_posture)
{
    JointSet& joints = m_robot.m_joints;
    for (auto const& [name, angle] : p_posture.angles)
    {
        JointId const id = joints.require(name);
        if (joints.getType(id) == JointType::Prismatic)
        {
            throw std::invalid_argument("Joint '" + name +
                                        "' slides: give it a Length");
        }
        joints.setHome(id, angle.value());
        joints.place(id, angle.value());
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        JointId const id = joints.require(name);
        if (joints.getType(id) != JointType::Prismatic)
        {
            throw std::invalid_argument("Joint '" + name +
                                        "' turns: give it Radians");
        }
        joints.setHome(id, length.value());
        joints.place(id, length.value());
    }
    m_robot.m_joints.hold();
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::setStartPose(Pose const& p_pose)
{
    m_start = p_pose;
    m_robot.m_base = BaseState{ p_pose, {} };
    m_true_base = m_robot.m_base;
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::reset()
{
    m_time = Seconds{};
    m_motion_meter.reset();
    m_robot.m_base = BaseState{ m_start, {} };
    m_true_base = m_robot.m_base;
    for (JointId id = 0; id < m_robot.m_joints.countJoints(); ++id)
    {
        m_robot.m_joints.place(id, m_robot.m_joints.getHome(id));
    }
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        m_robot.m_sensors[i].rewind();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotRuntime::step(Seconds p_dt)
{
    StepStatus const status = move(p_dt);
    if (status != StepStatus::INVALID_PERIOD)
    {
        sense();
    }
    return status;
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotRuntime::move(Seconds p_dt)
{
    // A step moves the clock forward; zero would loop a run forever.
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        return StepStatus::INVALID_PERIOD;
    }
    if (m_stage != Stage::ACTIVE)
    {
        activate(); // before the cycle: it may allocate
    }
    secure();
    write(p_dt);
    if (m_physics != nullptr)
    {
        m_physics->advance(p_dt);
    }
    read(p_dt);
    return m_health.ok ? StepStatus::OK : StepStatus::UNHEALTHY;
}

// -----------------------------------------------------------------------------
void RobotRuntime::secure()
{
    // A safe state is written whoever holds the actuator.
    WriterScope const safety(*m_robot.m_resources, SAFETY);
    for (std::size_t i = 0; i < m_robot.m_actuators.countDevices(); ++i)
    {
        if (!m_robot.m_actuators.isAvailable(i))
        {
            m_robot.m_actuators[i].disable(m_robot);
        }
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::write(Seconds p_dt)
{
    if (m_backend)
    {
        m_backend->write(*m_io, p_dt);
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::read(Seconds p_dt)
{
    std::optional<Seconds> clock;
    if (m_backend)
    {
        m_backend->read(*m_io);
        takeMeasuredBase();
        clock = m_backend->time();
    }
    checkHealth();
    // The backend gives the clock when it has one (simulated time, hardware
    // stamp); without one, the robot counts the steps.
    m_time = clock ? *clock : m_time + p_dt;
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::checkHealth()
{
    m_health = m_backend ? m_backend->getHealth() : RobotBackend::Health{};
    ResourceManager& resources = *m_robot.m_resources;
    ActuatorSet const& actuators = m_robot.m_actuators;
    if (!m_health.ok && m_health_failed.empty())
    {
        // Lost: the actuators are failed resources, so the next secure
        // puts them in their safe state and the skills see a fault.
        for (std::size_t i = 0; i < actuators.countDevices(); ++i)
        {
            ResourceId const id = actuators.getResource(i);
            if (resources.isAvailable(id))
            {
                resources.fail(id);
                m_health_failed.push_back(id);
            }
        }
    }
    else if (m_health.ok && !m_health_failed.empty())
    {
        // Back: only what the loss failed comes back (a fault of a scenario
        // on the same actuator stays).
        for (ResourceId const id : m_health_failed)
        {
            resources.restore(id);
        }
        m_health_failed.clear();
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::sense()
{
    m_motion_meter.update(m_robot.m_joints, m_time);

    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        if (m_robot.m_sensors.isAvailable(i))
        {
            m_robot.m_sensors[i].update(*this, m_time);
        }
        else
        {
            m_robot.m_sensors[i].invalidate();
        }
    }
}

} // namespace robotik
