// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file robotik_c.cpp
//! The C interface of robotik_c.h over the façades of RobotIK:
//! StandaloneRobot, StandaloneSimulation and EnvironmentPool.
//!
//! Where errors become codes: the C++ API reports a bad file or a bad input
//! with a @c Result, and a mistake in the calling code (an unknown joint
//! name written in C++) with an exception (the @c require* lookups). A C
//! caller has no exceptions, so every function that can fail runs its body
//! in @c guarded: an exception becomes @ref RK_ERROR and the message of
//! @ref rk_last_error. @c take turns a failed @c Result into such an
//! exception, so that one path handles both. A health problem of the robot
//! is neither: @c RobotRuntime::step returns it as a status, given to the
//! caller as @ref RK_UNHEALTHY.
//!
//! @par Contract
//! See robotik_c.h. Not real time: this file allocates (text, JSON).
// ****************************************************************************

#include "robotik_c.h"

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Simulation/Learning/Environment.hpp"
#include "RobotIK/Simulation/Package/Play.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Scene/Components/Robots.hpp"
#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include "HttpLanguageModels.hpp"

#include "Compages/World/Entity.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// ****************************************************************************
//! The bodies of an ECS world, as a program that draws them itself reads
//! them: the robots and their links, the objects, the actors.
//!
//! Why a list kept between calls: the poses come at each step, the bodies
//! rarely change. The caller reads the list once (rk_scene_bodies), then
//! only the poses, in the same order.
// ****************************************************************************
struct rk_scene
{
    //! The world read; it belongs to the object of the scene.
    compages::world::World* world = nullptr;
    //! The entities of the bodies, in the order of the last list.
    std::vector<compages::world::EntityId> bodies;
    //! The last text returned to the caller.
    std::string text;
};

// ****************************************************************************
//! A robot opened alone.
// ****************************************************************************
struct rk_robot
{
    robotik::StandaloneRobot standalone;
    //! Its scene, made at the first rk_robot_scene.
    std::unique_ptr<rk_scene> scene = nullptr;

    // -----------------------------------------------------------------------------
    robotik::Robot& robot()
    {
        return standalone.robot();
    }
};

// ****************************************************************************
//! A scenario played in this process.
// ****************************************************************************
struct rk_simulation
{
    robotik::StandaloneSimulation standalone;
    //! The last text returned to the caller: it lives until the next call.
    std::string text;
    //! Its scene, made at the first rk_simulation_scene.
    std::unique_ptr<rk_scene> scene = nullptr;

    // -----------------------------------------------------------------------------
    robotik::Simulation& simulation()
    {
        return standalone.simulation();
    }

    // -----------------------------------------------------------------------------
    robotik::Robot& robot()
    {
        return simulation().mission().team().robot();
    }
};

namespace {

//! The reason of the last failure of this thread (rk_last_error).
thread_local std::string t_error;

// ----------------------------------------------------------------------------
//! Runs @p p_body. An exception becomes the message of rk_last_error and the
//! value @p p_failed: no exception crosses the C interface.
// ----------------------------------------------------------------------------
template<class T, class F>
T guarded(T p_failed, F&& p_body) noexcept
{
    try
    {
        t_error.clear();
        return p_body();
    }
    catch (std::exception const& e)
    {
        t_error = e.what();
    }
    catch (...)
    {
        t_error = "unknown C++ exception";
    }
    return p_failed;
}

// ----------------------------------------------------------------------------
//! Stops the body of guarded with @p p_message.
// ----------------------------------------------------------------------------
[[noreturn]] void fail(std::string p_message)
{
    throw std::runtime_error(std::move(p_message));
}

// ----------------------------------------------------------------------------
//! The value of @p p_result, or fail with its error.
// ----------------------------------------------------------------------------
template<class T>
T take(robotik::Result<T>&& p_result)
{
    if (!p_result)
    {
        fail(p_result.error());
    }
    return p_result.take();
}

// ----------------------------------------------------------------------------
//! @p p_handle, or fail when it is null.
// ----------------------------------------------------------------------------
template<class T>
T& need(T* p_handle)
{
    if (p_handle == nullptr)
    {
        fail("null handle");
    }
    return *p_handle;
}

// ----------------------------------------------------------------------------
//! Writes a pose as x, y, z, qw, qx, qy, qz.
// ----------------------------------------------------------------------------
void writePose(robotik::Pose const& p_pose, double* p_out)
{
    p_out[0] = p_pose.position.x;
    p_out[1] = p_pose.position.y;
    p_out[2] = p_pose.position.z;
    p_out[3] = p_pose.rotation.w;
    p_out[4] = p_pose.rotation.x;
    p_out[5] = p_pose.rotation.y;
    p_out[6] = p_pose.rotation.z;
}

// ----------------------------------------------------------------------------
//! Reads a pose written as x, y, z, qw, qx, qy, qz.
// ----------------------------------------------------------------------------
robotik::Pose readPose(double const* p_in)
{
    robotik::Pose pose;
    pose.position.x = p_in[0];
    pose.position.y = p_in[1];
    pose.position.z = p_in[2];
    pose.rotation = { p_in[3], p_in[4], p_in[5], p_in[6] };
    return pose;
}

// ----------------------------------------------------------------------------
//! The posture of the joints of @p p_joints from an array in JointId order;
//! a NaN leaves the joint at its measure.
// ----------------------------------------------------------------------------
robotik::JointPosture postureOf(robotik::JointSet const& p_joints,
                                double const* p_values)
{
    robotik::JointPosture posture;
    for (robotik::JointId i = 0; i < p_joints.countJoints(); ++i)
    {
        if (std::isnan(p_values[i]))
        {
            continue;
        }
        if (p_joints.isPrismatic(i))
        {
            posture.lengths[p_joints.getName(i)] = robotik::Length(p_values[i]);
        }
        else
        {
            posture.angles[p_joints.getName(i)] = robotik::Radians(p_values[i]);
        }
    }
    return posture;
}

// ----------------------------------------------------------------------------
//! The robot of a handle of either kind (enum rk_owner).
// ----------------------------------------------------------------------------
robotik::Robot& robotOf(void* p_handle, int p_owner)
{
    switch (p_owner)
    {
        case RK_OWNER_ROBOT:
            return need(static_cast<rk_robot*>(p_handle)).robot();
        case RK_OWNER_SIMULATION:
            return need(static_cast<rk_simulation*>(p_handle)).robot();
        default:
            fail("unknown owner " + std::to_string(p_owner));
    }
}

// ----------------------------------------------------------------------------
//! The joint @p p_id of @p p_joints, or fail when it is out of range.
// ----------------------------------------------------------------------------
robotik::JointId jointOf(robotik::JointSet const& p_joints, int p_id)
{
    if (p_id < 0 || static_cast<std::size_t>(p_id) >= p_joints.countJoints())
    {
        fail("no joint " + std::to_string(p_id) + " (the robot has " +
             std::to_string(p_joints.countJoints()) + ")");
    }
    return static_cast<robotik::JointId>(p_id);
}

// ----------------------------------------------------------------------------
//! The limits of a joint, whatever its kind: lower, upper, velocity, effort
//! (4 values, SI units).
// ----------------------------------------------------------------------------
void limitsOf(robotik::JointSet const& p_joints,
              robotik::JointId p_id,
              double* p_out)
{
    if (p_joints.isPrismatic(p_id))
    {
        auto const l = p_joints.getLimits(p_joints.requirePrismatic(p_id));
        p_out[0] = l.lower.value();
        p_out[1] = l.upper.value();
        p_out[2] = l.velocity.value();
        p_out[3] = l.effort.value();
    }
    else
    {
        auto const l = p_joints.getLimits(p_joints.requireRevolute(p_id));
        p_out[0] = l.lower.value();
        p_out[1] = l.upper.value();
        p_out[2] = l.velocity.value();
        p_out[3] = l.effort.value();
    }
}

// ----------------------------------------------------------------------------
//! The checks of a run as JSON.
// ----------------------------------------------------------------------------
nlohmann::json checksOf(std::vector<robotik::Check> const& p_checks)
{
    nlohmann::json checks = nlohmann::json::array();
    for (robotik::Check const& c : p_checks)
    {
        checks.push_back({ { "name", c.text },
                           { "phase", robotik::toString(c.phase) },
                           { "verdict", robotik::toString(c.verdict) },
                           { "ok", c.holds },
                           { "value", c.value },
                           { "expected", c.expected },
                           { "time", c.time.value() },
                           { "detail", c.detail } });
    }
    return checks;
}

// ----------------------------------------------------------------------------
//! The non-empty lines of @p p_lines (null: none).
// ----------------------------------------------------------------------------
std::vector<std::string> split(char const* p_lines)
{
    std::vector<std::string> out;
    if (p_lines == nullptr)
    {
        return out;
    }
    std::string const text(p_lines);
    std::size_t start = 0;
    while (start < text.size())
    {
        std::size_t const end = text.find('\n', start);
        std::string line = text.substr(
            start, end == std::string::npos ? std::string::npos : end - start);
        if (!line.empty())
        {
            out.push_back(std::move(line));
        }
        if (end == std::string::npos)
        {
            break;
        }
        start = end + 1U;
    }
    return out;
}

// ----------------------------------------------------------------------------
//! Attaches the view the C maker makes to @p p_feed (the maker comes from
//! librobotik-viewer-c, which owns the view); nothing for NULL (headless).
//! @return True when a view was attached.
// ----------------------------------------------------------------------------
bool watch(rk_view_maker const* p_view, robotik::SceneFeed& p_feed)
{
    if (p_view == nullptr || p_view->make == nullptr)
    {
        return false;
    }
    if (p_view->make(&p_feed, p_view->user) == nullptr)
    {
        throw std::runtime_error("the view could not be made");
    }
    return true;
}

// ----------------------------------------------------------------------------
//! Throws when a camera of the scenario waits for pictures that no view
//! draws (perception: sensed without a view): the error of a load.
// ----------------------------------------------------------------------------
void requirePictures(robotik::StandaloneSimulation& p_opened)
{
    if (robotik::Result<void> seen = p_opened.simulation().mission().checkPictures(); !seen)
    {
        fail(seen.error());
    }
}

// ----------------------------------------------------------------------------
//! Opens a scenario with the library of its package. RobotIK looks for the
//! plugin packages next to the program, which is not RobotIK here (Python):
//! @p p_plugins names their folder.
// ----------------------------------------------------------------------------
robotik::Result<robotik::StandaloneSimulation>
openScenario(char const* p_file,
             char const* p_plugins,
             robotik::ScenarioChoices p_choices = {})
{
    if (p_file == nullptr)
    {
        return robotik::failure("no scenario file");
    }
    // The language models over HTTP, as robotik-run has them (once).
    robotik::addHttpLanguageModels();
    if (p_plugins != nullptr && *p_plugins != '\0')
    {
        p_choices.plugins = p_plugins;
    }
    return robotik::openScenario(p_file, p_choices);
}

// ----------------------------------------------------------------------------
//! The turn from the world of the simulation (z up, RobotIK) to the world of
//! Compages (y up): the turn the URDF loader gives the root of a robot, and
//! the cell its world frame (RobotScene::getUrdfFrame).
// ----------------------------------------------------------------------------
compages::Quatf const& compagesFromRobotik()
{
    static compages::Quatf const up = compages::Quatf::fromAngleAxis(
        units::angle::radian_t(-0.5 * std::numbers::pi),
        compages::Vector3f(1.0f, 0.0f, 0.0f));
    return up;
}

// ----------------------------------------------------------------------------
//! Lists the bodies of the world of @p p_scene in its list, and returns them
//! as JSON: robots and their links (depth first), then objects and actors.
// ----------------------------------------------------------------------------
nlohmann::json listBodies(rk_scene& p_scene)
{
    compages::world::World& world = *p_scene.world;
    p_scene.bodies.clear();
    nlohmann::json bodies = nlohmann::json::array();
    auto add = [&](compages::world::EntityId p_id, char const* p_kind, int p_parent)
    {
        nlohmann::json body = { { "name", world.name(p_id) },
                                { "kind", p_kind },
                                { "parent", p_parent } };
        if (auto const* shape = world.has<robotik::ecs::Shape>(p_id)
                                    ? &world.get<robotik::ecs::Shape>(p_id)
                                    : nullptr)
        {
            body["size"] = { shape->size[0].value(), shape->size[1].value(),
                             shape->size[2].value() };
            body["color"] = { shape->color[0], shape->color[1], shape->color[2] };
        }
        bodies.push_back(std::move(body));
        p_scene.bodies.push_back(p_id);
        return static_cast<int>(p_scene.bodies.size()) - 1;
    };
    // A link is a named entity under the root of a robot: the URDF loader
    // names one entity per link, the tool hangs on the flange.
    auto links = [&](auto&& p_self, compages::world::EntityId p_parent, int p_index) -> void
    {
        for (compages::world::EntityId child = world.firstChild(p_parent); child.valid();
             child = world.nextSibling(child))
        {
            if (!world.name(child).empty())
            {
                p_self(p_self, child, add(child, "link", p_index));
            }
        }
    };
    std::vector<compages::world::EntityId> robots;
    std::as_const(world).each<robotik::ecs::RobotTag>(
        [&](compages::world::EntityId p_id, robotik::ecs::RobotTag const&)
        { robots.push_back(p_id); });
    for (compages::world::EntityId robot : robots)
    {
        links(links, robot, add(robot, "robot", -1));
    }
    // The objects of the world file, without the shapes drawn for the eye.
    std::vector<compages::world::EntityId> shapes;
    std::as_const(world).each<robotik::ecs::Shape>(
        [&](compages::world::EntityId p_id, robotik::ecs::Shape const&)
        {
            if (!world.has<robotik::ecs::Decoration>(p_id))
            {
                shapes.push_back(p_id);
            }
        });
    for (compages::world::EntityId id : shapes)
    {
        bool const bin = world.get<robotik::ecs::Shape>(id).type ==
                         robotik::ecs::Shape::Type::CONTAINER;
        add(id, bin ? "container" : "box", -1);
    }
    // The actors: the other entities of the world frame of a cell.
    compages::world::EntityId const frame = world.lookup("robotik.world").id();
    if (frame.valid())
    {
        for (compages::world::EntityId child = world.firstChild(frame); child.valid();
             child = world.nextSibling(child))
        {
            if (!world.name(child).empty() && !world.has<robotik::ecs::Shape>(child) &&
                !world.has<robotik::ecs::RobotTag>(child))
            {
                add(child, "actor", -1);
            }
        }
    }
    return bodies;
}

// ----------------------------------------------------------------------------
//! Writes the pose of each listed body in the world of the simulation.
// ----------------------------------------------------------------------------
int writePoses(rk_scene& p_scene, double* p_out, int p_capacity)
{
    if (p_scene.bodies.empty())
    {
        listBodies(p_scene);
    }
    compages::world::World const& world = *p_scene.world;
    compages::Quatf const back = compagesFromRobotik().conjugate();
    double const nan = std::numeric_limits<double>::quiet_NaN();
    int const count = static_cast<int>(p_scene.bodies.size());
    for (int i = 0; i < std::min(count, std::max(0, p_capacity)); ++i)
    {
        double* const out = p_out + 7 * i;
        compages::world::EntityId const id = p_scene.bodies[static_cast<std::size_t>(i)];
        if (!world.alive(id))
        {
            std::fill(out, out + 7, nan);
            continue;
        }
        compages::Matrix44f const& matrix = world.worldMatrix(id);
        compages::Vector3f const position = back * compages::translation(matrix);
        compages::Quatf const rotation = back * compages::Quatf::fromMatrix(matrix);
        for (std::size_t k = 0; k < 3U; ++k)
        {
            out[k] = static_cast<double>(position[k]);
        }
        for (std::size_t k = 0; k < 4U; ++k)
        {
            out[3U + k] = static_cast<double>(rotation[k]);
        }
    }
    return count;
}

// ----------------------------------------------------------------------------
//! The inputs of rk_run: one name=value per line.
// ----------------------------------------------------------------------------
std::map<std::string, std::string, std::less<>> inputsOf(char const* p_text)
{
    std::map<std::string, std::string, std::less<>> inputs;
    std::istringstream lines(p_text == nullptr ? "" : p_text);
    std::string line;
    while (std::getline(lines, line))
    {
        if (line.empty())
        {
            continue;
        }
        std::size_t const equal = line.find('=');
        if (equal == std::string::npos || equal == 0U)
        {
            fail("input '" + line + "': write name=value");
        }
        inputs[line.substr(0U, equal)] = line.substr(equal + 1U);
    }
    return inputs;
}

// ****************************************************************************
//! What the generic learning environment reads and rewards, the same for
//! every copy of the pool.
// ****************************************************************************
struct LearningSpec
{
    std::string file;
    std::string plugins;                   //!< Folder of the plugin packages.
    std::string robot;                     //!< Empty: the only robot.
    std::vector<std::string> observations; //!< Conditions after the joints.
    std::vector<std::string> rewards;      //!< Conditions, summed with weights.
    std::vector<double> weights;           //!< One per reward condition.
    double success = 0.0;  //!< Reward added when the scenario passes.
    double failure = 0.0;  //!< Reward added when it fails.
    double control = 0.05; //!< Seconds between two actions.
    double physics = 0.01; //!< Seconds of one physics step.
    std::uint32_t max_steps = 0; //!< 0: no time limit.
};

// ****************************************************************************
//! One scenario file as a learning environment: the action is the target of
//! every joint of the robot, the observation the positions and speeds of
//! the joints then the value of each observed condition, the reward the
//! weighted sum of the reward conditions. The episode ends with the
//! scenario (success when it passed) or after max_steps (time limit).
//!
//! Why here and not in Simulation/Learning: it was the native part of
//! PyRobotIK; it moves to the core when a C++ user needs it.
// ****************************************************************************
class ScenarioEnvironment final: public robotik::Environment
{
public:

    // -----------------------------------------------------------------------------
    ScenarioEnvironment(LearningSpec const& p_spec, rk_view_maker const* p_view)
        : m_spec(p_spec),
          m_standalone(take(openScenario(p_spec.file.c_str(), p_spec.plugins.c_str())))
    {
        // The workers step the copies where no OpenGL context is current:
        // the camera pictures wait for rk_pool_step to ask them.
        m_standalone.getFeed().setDeferred(true);
        m_watched = watch(p_view, m_standalone.getFeed());
        requirePictures(m_standalone);
        m_joints = robot().getJoints().countJoints();
        refuseHeldJoints();
    }

    // -----------------------------------------------------------------------------
    //! The ECS world of the copy: its bodies.
    compages::world::World& world()
    {
        return m_standalone.getWorld();
    }

    // -----------------------------------------------------------------------------
    //! @return True when a view watches the copy.
    bool isWatched() const
    {
        return m_watched;
    }

    // -----------------------------------------------------------------------------
    //! What a view of the copy follows.
    robotik::SceneFeed& feed()
    {
        return m_standalone.getFeed();
    }

    // -----------------------------------------------------------------------------
    std::size_t observationSize() const override
    {
        return 2U * m_joints + m_spec.observations.size();
    }

    // -----------------------------------------------------------------------------
    std::size_t actionSize() const override
    {
        return m_joints;
    }

    // -----------------------------------------------------------------------------
    void reset(robotik::Seed p_seed, std::span<float> p_observation) override
    {
        m_standalone.simulation().reset(p_seed);
        m_steps = 0;
        observe(p_observation);
    }

    // -----------------------------------------------------------------------------
    robotik::StepResult step(std::span<float const> p_action,
                             std::span<float> p_observation) override
    {
        robotik::Simulation& sim = m_standalone.simulation();
        robotik::JointSet& joints = robot().getJoints();
        for (robotik::JointId i = 0; i < m_joints; ++i)
        {
            joints.moveTo(i, static_cast<double>(p_action[i]));
        }
        int const substeps = std::max(
            1, static_cast<int>(std::lround(m_spec.control / m_spec.physics)));
        for (int k = 0; k < substeps && !sim.finished(); ++k)
        {
            sim.step(robotik::Seconds(m_spec.physics));
        }
        ++m_steps;
        observe(p_observation);

        robotik::StepResult result;
        double reward = 0.0;
        for (std::size_t r = 0; r < m_spec.rewards.size(); ++r)
        {
            robotik::Evaluation const e = sim.evaluate(m_spec.rewards[r]);
            reward += m_spec.weights[r] * (e.known ? e.value : 0.0);
        }
        if (sim.finished())
        {
            bool const passed = sim.passed();
            reward += passed ? m_spec.success : m_spec.failure;
            result.end = passed ? robotik::EpisodeEnd::Success
                                : robotik::EpisodeEnd::Failure;
        }
        else if (m_spec.max_steps > 0U && m_steps >= m_spec.max_steps)
        {
            result.end = robotik::EpisodeEnd::TimeLimit;
        }
        result.reward = static_cast<float>(reward);
        return result;
    }

    // -----------------------------------------------------------------------------
    //! The robot driven: the one named by the spec, or the only one.
    robotik::Robot& robot()
    {
        robotik::RobotTeam& team = m_standalone.simulation().mission().team();
        return m_spec.robot.empty() ? team.robot()
                                    : team.requireRobot(m_spec.robot);
    }

private:

    // -----------------------------------------------------------------------------
    //! The actions of the pool command the joints directly, as a command
    //! outside the skills. When the scenario has a controller (behavior
    //! tree, planner, GRAFCET), a skill it runs that reserves the resource
    //! of a joint alone would refuse them on a worker thread: refuse the
    //! scenario now, with the names. A skill that only the plugin registers,
    //! and no controller runs, holds nothing.
    void refuseHeldJoints()
    {
        robotik::Mission const& mission = m_standalone.simulation().mission();
        if (mission.planner() == nullptr && mission.grafcet() == nullptr &&
            mission.tree() == nullptr)
        {
            return;
        }
        robotik::JointSet const& joints = robot().getJoints();
        robotik::SkillScheduler const& skills =
            mission.skills();
        if (joints.getArbiter() != &skills.getResources())
        {
            return;
        }
        for (robotik::SkillId id = 0; id < skills.size(); ++id)
        {
            for (robotik::ResourceRequirement const& need : skills.description(id).resources)
            {
                if (need.access != robotik::Access::Exclusive)
                {
                    continue;
                }
                for (robotik::JointId joint = 0; joint < m_joints; ++joint)
                {
                    if (joints.getGuard(joint) == need.id)
                    {
                        fail("the controller of the scenario runs skills, and the skill '" + skills.name(id) + "' reserves '" +
                             skills.getResources().getName(need.id) + "', which drives the joint '" +
                             std::string(joints.getName(joint)) +
                             "' that the actions of the pool command: give a scenario whose controller "
                             "does not move this robot (as a .rl.yaml file)");
                    }
                }
            }
        }
    }

    // -----------------------------------------------------------------------------
    void observe(std::span<float> p_observation)
    {
        robotik::JointSet const& joints = robot().getJoints();
        auto const positions = joints.getPositions();
        auto const velocities = joints.getVelocities();
        for (std::size_t i = 0; i < m_joints; ++i)
        {
            p_observation[i] = static_cast<float>(positions[i]);
            p_observation[m_joints + i] = static_cast<float>(velocities[i]);
        }
        for (std::size_t o = 0; o < m_spec.observations.size(); ++o)
        {
            robotik::Evaluation const e =
                m_standalone.simulation().evaluate(m_spec.observations[o]);
            p_observation[2U * m_joints + o] =
                static_cast<float>(e.known ? e.value : 0.0);
        }
    }

    LearningSpec m_spec;
    robotik::StandaloneSimulation m_standalone;
    //! A view watches the copy (@ref isWatched).
    bool m_watched = false;
    std::size_t m_joints = 0;
    std::uint32_t m_steps = 0;
};

} // namespace

// ****************************************************************************
//! Copies of a scenario as learning environments.
// ****************************************************************************
struct rk_pool
{
    LearningSpec spec;
    std::unique_ptr<robotik::EnvironmentPool> pool;
    //! EpisodeEnd of each environment at the last step (0: still running).
    std::vector<std::uint8_t> ends;
    //! Episodes of the pool already read.
    std::size_t seen = 0;
    //! The last text returned to the caller.
    std::string text;
    //! The scene of each copy, made at its first rk_pool_scene.
    std::vector<std::unique_ptr<rk_scene>> scenes;
    //! The copies render their robot cameras after each rk_pool_step.
    bool cameras = false;

    // -----------------------------------------------------------------------------
    //! Copy @p p_copy, or throws when the pool has none of this index.
    ScenarioEnvironment& copy(int p_copy)
    {
        if (p_copy < 0 || static_cast<std::size_t>(p_copy) >= pool->size())
        {
            fail("no copy " + std::to_string(p_copy) + " in a pool of " +
                 std::to_string(pool->size()));
        }
        return static_cast<ScenarioEnvironment&>(pool->environment(static_cast<std::size_t>(p_copy)));
    }

    // -----------------------------------------------------------------------------
    //! The copies draw the pictures their cameras asked for during the step,
    //! on this thread, where the OpenGL context is current.
    void renderCameras()
    {
        if (!cameras)
        {
            return;
        }
        for (std::size_t i = 0; i < pool->size(); ++i)
        {
            if (ScenarioEnvironment& watched = copy(static_cast<int>(i)); watched.isWatched())
            {
                watched.feed().renderCameras();
            }
        }
    }

    // -----------------------------------------------------------------------------
    //! The joints of the first environment: the same in every copy.
    robotik::JointSet const& joints()
    {
        return static_cast<ScenarioEnvironment&>(pool->environment(0))
            .robot()
            .getJoints();
    }
};

// ============================================================================
// Results and errors
// ============================================================================

// ----------------------------------------------------------------------------
RK_API int rk_api_version(void)
{
    return RK_API_VERSION;
}

// ----------------------------------------------------------------------------
RK_API char const* rk_last_error(void)
{
    return t_error.c_str();
}

// ============================================================================
// A robot opened alone
// ============================================================================

// ----------------------------------------------------------------------------
RK_API rk_robot* rk_robot_open(char const* p_model,
                               int p_physics,
                               int p_floor,
                               int p_floating,
                               rk_view_maker const* p_view)
{
    return guarded<rk_robot*>(nullptr, [&]() -> rk_robot* {
        if (p_model == nullptr)
        {
            fail("no robot model");
        }
        robotik::StandaloneRobot::Setup setup;
        if (p_physics == 0)
        {
            setup.physics = std::nullopt;
        }
        else
        {
            robotik::MujocoOptions physics;
            physics.floating_base = p_floating != 0;
            physics.floor = p_floor != 0;
            setup.physics = physics;
        }
        auto handle = std::make_unique<rk_robot>(
            rk_robot{ take(robotik::StandaloneRobot::open(p_model, setup)), nullptr });
        watch(p_view, handle->standalone.getFeed());
        return handle.release();
    });
}

// ----------------------------------------------------------------------------
RK_API void rk_robot_close(rk_robot* p_robot)
{
    delete p_robot;
}

// ----------------------------------------------------------------------------
//! The status of each period is read: a lost link stops the loop and is
//! returned (RK_UNHEALTHY), a bad period is an error of the caller. Steps
//! through the StandaloneRobot (not its runtime) so that its scene follows.
RK_API int rk_robot_step(rk_robot* p_robot, double p_dt, int p_count)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rk_robot& handle = need(p_robot);
        for (int i = 0; i < p_count; ++i)
        {
            switch (handle.standalone.step(robotik::Seconds(p_dt)))
            {
                case robotik::RobotRuntime::StepStatus::OK:
                    break;
                case robotik::RobotRuntime::StepStatus::UNHEALTHY:
                    return RK_UNHEALTHY;
                case robotik::RobotRuntime::StepStatus::INVALID_PERIOD:
                    fail("step: the period " + std::to_string(p_dt) +
                         " s is not positive and finite");
            }
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_robot_health(rk_robot* p_robot, char const** p_why)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::RobotBackend::Health const& health =
            need(p_robot).standalone.runtime().getHealth();
        if (p_why != nullptr)
        {
            *p_why = health.why;
        }
        return health.ok ? 1 : 0;
    });
}

// ----------------------------------------------------------------------------
RK_API double rk_robot_time(rk_robot* p_robot)
{
    return guarded(std::numeric_limits<double>::quiet_NaN(), [&] {
        return need(p_robot).standalone.runtime().getTime().value();
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_robot_name(rk_robot* p_robot)
{
    return guarded<char const*>(nullptr, [&] {
        return need(p_robot).robot().getName().c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_robot_tool(rk_robot* p_robot)
{
    return guarded<char const*>(nullptr, [&] {
        return need(p_robot).robot().getTool().c_str();
    });
}

// ============================================================================
// Joints and kinematics
// ============================================================================

// ----------------------------------------------------------------------------
RK_API int rk_joint_count(void* p_handle, int p_owner)
{
    return guarded(static_cast<int>(RK_ERROR), [&] {
        return static_cast<int>(robotOf(p_handle, p_owner).getJoints().countJoints());
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_joint_name(void* p_handle, int p_owner, int p_id)
{
    return guarded<char const*>(nullptr, [&] {
        robotik::JointSet const& joints = robotOf(p_handle, p_owner).getJoints();
        return joints.getName(jointOf(joints, p_id)).c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_joint_info(void* p_handle, int p_owner, int p_id, double* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::JointSet const& joints = robotOf(p_handle, p_owner).getJoints();
        robotik::JointId const id = jointOf(joints, p_id);
        p_out[0] = joints.isPrismatic(id) ? 1.0 : 0.0;
        limitsOf(joints, id, p_out + 1);
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_joint_state(void* p_handle, int p_owner, double* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::JointSet const& joints = robotOf(p_handle, p_owner).getJoints();
        std::size_t const n = joints.countJoints();
        auto const p = joints.getPositions();
        auto const v = joints.getVelocities();
        auto const e = joints.getEfforts();
        for (std::size_t i = 0; i < n; ++i)
        {
            p_out[i] = p[i];
            p_out[n + i] = v[i];
            p_out[2U * n + i] = e[i];
            p_out[3U * n + i] = joints.getTarget(static_cast<robotik::JointId>(i));
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_joint_command(void* p_handle,
                            int p_owner,
                            int p_id,
                            int p_mode,
                            double p_value)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::JointSet& joints = robotOf(p_handle, p_owner).getJoints();
        robotik::JointId const id = jointOf(joints, p_id);
        switch (p_mode)
        {
            case RK_JOINT_POSITION: joints.moveTo(id, p_value); break;
            case RK_JOINT_VELOCITY: joints.spin(id, p_value); break;
            case RK_JOINT_EFFORT: joints.push(id, p_value); break;
            case RK_JOINT_HOLD: joints.hold(id); break;
            case RK_JOINT_RELEASE: joints.release(id); break;
            default: fail("unknown joint command " + std::to_string(p_mode));
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_joint_reached(void* p_handle,
                            int p_owner,
                            int p_id,
                            double p_tolerance)
{
    return guarded(static_cast<int>(RK_ERROR), [&] {
        robotik::JointSet const& joints = robotOf(p_handle, p_owner).getJoints();
        return joints.hasReached(jointOf(joints, p_id), p_tolerance) ? 1 : 0;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_frame_pose(void* p_handle,
                         int p_owner,
                         char const* p_frame,
                         double const* p_joints,
                         int p_world,
                         double* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::Robot& robot = robotOf(p_handle, p_owner);
        if (p_frame == nullptr)
        {
            fail("no frame");
        }
        if (p_joints != nullptr)
        {
            writePose(robot.requireFramePose(p_frame,
                                             postureOf(robot.getJoints(), p_joints)),
                      p_out);
        }
        else if (p_world != 0)
        {
            writePose(robot.requireWorldPose(p_frame), p_out);
        }
        else
        {
            writePose(robot.requireFramePose(p_frame), p_out);
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_inverse_kinematics(void* p_handle,
                                 int p_owner,
                                 char const* p_frame,
                                 double const* p_target,
                                 int p_goal,
                                 double const* p_seed,
                                 double* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::Robot& robot = robotOf(p_handle, p_owner);
        if (p_frame == nullptr)
        {
            fail("no frame");
        }
        if (p_goal < RK_IK_POSE || p_goal > RK_IK_ORIENTATION)
        {
            fail("unknown inverse kinematics goal " + std::to_string(p_goal));
        }
        auto const goal = static_cast<robotik::IkGoal>(p_goal);
        // An unknown frame is an error, not "out of reach".
        (void)robot.requireFramePose(p_frame);
        std::optional<std::vector<double>> const q =
            p_seed == nullptr
                ? robot.inverseKinematics(p_frame, readPose(p_target), goal)
                : robot.inverseKinematics(p_frame, readPose(p_target),
                                          postureOf(robot.getJoints(), p_seed),
                                          goal);
        if (!q)
        {
            return 0;
        }
        std::memcpy(p_out, q->data(), q->size() * sizeof(double));
        return 1;
    });
}

// ============================================================================
// A scenario played in this process
// ============================================================================

// ----------------------------------------------------------------------------
RK_API rk_simulation* rk_simulation_open(char const* p_file,
                                         char const* p_plugins,
                                         rk_view_maker const* p_view)
{
    return guarded<rk_simulation*>(nullptr, [&]() -> rk_simulation* {
        auto handle = std::make_unique<rk_simulation>(
            rk_simulation{ take(openScenario(p_file, p_plugins)), {}, nullptr });
        watch(p_view, handle->standalone.getFeed());
        requirePictures(handle->standalone);
        return handle.release();
    });
}

// ----------------------------------------------------------------------------
RK_API void rk_simulation_close(rk_simulation* p_sim)
{
    delete p_sim;
}

// ----------------------------------------------------------------------------
RK_API int rk_simulation_reset(rk_simulation* p_sim, long long p_seed)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::Simulation& sim = need(p_sim).simulation();
        if (p_seed < 0)
        {
            sim.reset();
        }
        else
        {
            sim.reset(robotik::Seed(static_cast<std::uint64_t>(p_seed)));
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_simulation_step(rk_simulation* p_sim, double p_dt, int p_count)
{
    return guarded(static_cast<int>(RK_ERROR), [&] {
        robotik::Simulation& sim = need(p_sim).simulation();
        for (int i = 0; i < p_count && !sim.finished(); ++i)
        {
            sim.step(robotik::Seconds(p_dt));
        }
        return sim.finished() ? 1 : 0;
    });
}

// ----------------------------------------------------------------------------
RK_API double rk_simulation_time(rk_simulation* p_sim)
{
    return guarded(std::numeric_limits<double>::quiet_NaN(), [&] {
        return need(p_sim).standalone.simulation().time().value();
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_simulation_conclude(rk_simulation* p_sim)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        need(p_sim).simulation().conclude();
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_simulation_state(rk_simulation* p_sim)
{
    return guarded<char const*>(nullptr, [&] {
        rk_simulation& handle = need(p_sim);
        robotik::Simulation& sim = handle.simulation();
        char const* status = "IDLE";
        switch (sim.mission().status())
        {
            case robotik::Status::IDLE: status = "IDLE"; break;
            case robotik::Status::RUNNING: status = "RUNNING"; break;
            case robotik::Status::SUCCESS: status = "SUCCESS"; break;
            case robotik::Status::FAILURE: status = "FAILURE"; break;
        }
        nlohmann::json const state = {
            { "scenario", sim.scenario().mission.id },
            { "time", sim.time().value() },
            { "seed", sim.seed().value },
            { "outcome", robotik::toString(sim.outcome()) },
            { "finished", sim.finished() },
            { "passed", sim.passed() },
            { "status", status },
            { "checks", checksOf(sim.checks()) }
        };
        handle.text = state.dump();
        return handle.text.c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_simulation_evaluate(rk_simulation* p_sim,
                                          char const* p_condition)
{
    return guarded<char const*>(nullptr, [&] {
        rk_simulation& handle = need(p_sim);
        if (p_condition == nullptr)
        {
            fail("no condition");
        }
        // A condition that does not compile is an error, not a value unknown
        // now.
        auto const compiled = robotik::compileCondition(
            p_condition, handle.simulation().mission().vocabulary());
        if (!compiled)
        {
            fail(compiled.error());
        }
        robotik::Evaluation const e = handle.simulation().evaluate(p_condition);
        handle.text = nlohmann::json{ { "known", e.known },
                                      { "holds", e.holds },
                                      { "value", e.value },
                                      { "expected", e.expected },
                                      { "detail", e.detail } }
                          .dump();
        return handle.text.c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_simulation_achieve(rk_simulation* p_sim, char const* p_goals)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::Simulation& sim = need(p_sim).simulation();
        std::optional<robotik::PlannerSpec> const& planned =
            sim.scenario().mission.controller.planner;
        if (!planned)
        {
            fail("the scenario has no planner (controller: { planner: { domain: ... } }): "
                 "achieve() needs its PDDL domain");
        }
        robotik::PlannerSpec spec = *planned;
        spec.goal.clear();
        spec.goal_pddl.clear();
        for (std::string const& line : split(p_goals))
        {
            spec.goal.push_back(take(robotik::parseLiteral(line)));
        }
        sim.mission().achieve(std::move(spec));
        return RK_OK;
    });
}

// ============================================================================
// Reinforcement learning
// ============================================================================

// ----------------------------------------------------------------------------
RK_API rk_pool* rk_pool_open(char const* p_file,
                             char const* p_plugins,
                             char const* p_robot,
                             int p_count,
                             int p_threads,
                             unsigned long long p_seed,
                             char const* p_observe,
                             char const* p_rewards,
                             double const* p_weights,
                             double p_success,
                             double p_failure,
                             double p_control,
                             double p_physics,
                             int p_max_steps,
                             rk_view_maker const* p_view,
                             int p_shown,
                             rk_view_maker const* p_eyes)
{
    return guarded<rk_pool*>(nullptr, [&]() -> rk_pool* {
        if (p_file == nullptr)
        {
            fail("no scenario file");
        }
        if (p_count <= 0)
        {
            fail("a pool needs at least one environment");
        }
        if (!(p_control > 0.0) || !(p_physics > 0.0))
        {
            fail("the control and physics periods must be positive");
        }
        if (p_shown < 0 || p_shown > p_count)
        {
            fail("the environments shown are between 0 and the count of the pool");
        }
        auto handle = std::make_unique<rk_pool>();
        LearningSpec& spec = handle->spec;
        spec.file = p_file;
        spec.plugins = p_plugins == nullptr ? "" : p_plugins;
        spec.robot = p_robot == nullptr ? "" : p_robot;
        spec.observations = split(p_observe);
        spec.rewards = split(p_rewards);
        if (!spec.rewards.empty() && p_weights == nullptr)
        {
            fail("one weight per reward condition is needed");
        }
        if (!spec.rewards.empty())
        {
            spec.weights.assign(p_weights, p_weights + spec.rewards.size());
        }
        spec.success = p_success;
        spec.failure = p_failure;
        spec.control = p_control;
        spec.physics = p_physics;
        spec.max_steps = static_cast<std::uint32_t>(std::max(0, p_max_steps));
        LearningSpec const copy = spec;
        // The makers live in the caller, at least until this call returns.
        rk_view_maker const* const view = p_view != nullptr && p_view->make != nullptr ? p_view : nullptr;
        rk_view_maker const* const eyes = p_eyes;
        auto const shown = static_cast<std::size_t>(p_shown);
        // The pool builds its environments on this thread: the ones shown
        // load their meshes where the OpenGL context is current.
        handle->pool = std::make_unique<robotik::EnvironmentPool>(
            static_cast<std::size_t>(p_count),
            [copy, view, eyes, shown](std::size_t p_index)
            {
                return std::make_unique<ScenarioEnvironment>(
                    copy, p_index < shown && view ? view : eyes);
            },
            robotik::Seed(p_seed),
            static_cast<std::size_t>(std::max(0, p_threads)));
        handle->ends.assign(static_cast<std::size_t>(p_count), 0U);
        // The cameras a sensed scenario asks for are drawn after the step,
        // on this thread.
        for (int i = 0; i < p_count; ++i)
        {
            handle->cameras = handle->cameras || handle->copy(i).isWatched();
        }
        return handle.release();
    });
}

// ----------------------------------------------------------------------------
RK_API void rk_pool_close(rk_pool* p_pool)
{
    delete p_pool;
}

// ----------------------------------------------------------------------------
RK_API int rk_pool_sizes(rk_pool* p_pool, long long* p_out)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::EnvironmentPool const& pool = *need(p_pool).pool;
        p_out[0] = static_cast<long long>(pool.size());
        p_out[1] = static_cast<long long>(pool.observationSize());
        p_out[2] = static_cast<long long>(pool.actionSize());
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_pool_buffers(rk_pool* p_pool,
                           float** p_actions,
                           float const** p_observations,
                           float const** p_rewards,
                           uint8_t const** p_dones,
                           uint8_t const** p_ends)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rk_pool& handle = need(p_pool);
        *p_actions = handle.pool->actions().data();
        *p_observations = handle.pool->observations().data();
        *p_rewards = handle.pool->rewards().data();
        *p_dones = handle.pool->dones().data();
        *p_ends = handle.ends.data();
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_pool_reset(rk_pool* p_pool)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rk_pool& handle = need(p_pool);
        handle.pool->reset();
        handle.renderCameras();
        handle.seen = handle.pool->episodes().size();
        std::fill(handle.ends.begin(), handle.ends.end(), 0U);
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
//! ends[i] gets the EpisodeEnd of the episode that environment i finished at
//! this step: the episodes the pool recorded since the last read.
RK_API int rk_pool_step(rk_pool* p_pool)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rk_pool& handle = need(p_pool);
        handle.pool->step();
        handle.renderCameras();
        std::fill(handle.ends.begin(), handle.ends.end(), 0U);
        auto const episodes = handle.pool->episodes();
        for (std::size_t k = handle.seen; k < episodes.size(); ++k)
        {
            handle.ends[episodes[k].environment] =
                static_cast<std::uint8_t>(episodes[k].end);
        }
        handle.seen = episodes.size();
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_pool_joint_names(rk_pool* p_pool)
{
    return guarded<char const*>(nullptr, [&] {
        rk_pool& handle = need(p_pool);
        robotik::JointSet const& joints = handle.joints();
        handle.text.clear();
        for (robotik::JointId i = 0; i < joints.countJoints(); ++i)
        {
            handle.text += joints.getName(i);
            handle.text += '\n';
        }
        return handle.text.c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_pool_joint_limits(rk_pool* p_pool, double* p_lower, double* p_upper)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        robotik::JointSet const& joints = need(p_pool).joints();
        for (robotik::JointId i = 0; i < joints.countJoints(); ++i)
        {
            double limits[4];
            limitsOf(joints, i, limits);
            p_lower[i] = limits[0];
            p_upper[i] = limits[1];
        }
        return RK_OK;
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_run(char const* p_file,
                          long long p_seed,
                          char const* p_inputs,
                          char const* p_llm,
                          char const* p_plugins,
                          int p_trace,
                          rk_view_maker const* p_view,
                          rk_stepped p_stepped,
                          void* p_user)
{
    // The report of the last run of this thread.
    thread_local std::string t_report;
    return guarded<char const*>(nullptr, [&] {
        robotik::ScenarioChoices choices;
        choices.inputs = inputsOf(p_inputs);
        choices.llm = p_llm == nullptr ? "" : p_llm;
        robotik::StandaloneSimulation opened =
            take(openScenario(p_file, p_plugins, std::move(choices)));
        watch(p_view, opened.getFeed());
        requirePictures(opened);
        robotik::RunOptions options;
        if (p_seed >= 0)
        {
            options.seed = static_cast<std::uint64_t>(p_seed);
        }
        options.log = p_trace != 0 ? &std::cout : nullptr;
        rk_scene scene;
        scene.world = &opened.getWorld();
        if (p_stepped != nullptr)
        {
            options.stepped = [p_stepped, p_user, &scene](robotik::Simulation const& p_simulation)
            { return p_stepped(p_simulation.time().value(), &scene, p_user) == 0; };
        }
        robotik::RunReport report;
        report.experiment = opened.simulation().scenario().mission.id;
        report.runs.push_back(robotik::playRun(opened, options));
        if (p_trace != 0)
        {
            robotik::writeTrace(opened.simulation(), std::cout);
            std::cout << std::flush;
        }
        std::ostringstream json;
        robotik::writeJson(report, json);
        t_report = json.str();
        return t_report.c_str();
    });
}

// ============================================================================
// Sensors
// ============================================================================

// ----------------------------------------------------------------------------
//! The text of the last rk_sensors of this thread (a robot opened alone has
//! no text of its own).
// ----------------------------------------------------------------------------
static std::string& sensorText()
{
    thread_local std::string t_text;
    return t_text;
}

// ----------------------------------------------------------------------------
//! The name of the type of a sensor, as rk_sensors writes it.
// ----------------------------------------------------------------------------
static char const* sensorType(robotik::Sensor const& p_sensor)
{
    if (dynamic_cast<robotik::Camera const*>(&p_sensor) != nullptr)
    {
        return "camera";
    }
    if (dynamic_cast<robotik::Imu const*>(&p_sensor) != nullptr)
    {
        return "imu";
    }
    if (dynamic_cast<robotik::RangeScanner const*>(&p_sensor) != nullptr)
    {
        return "range";
    }
    if (dynamic_cast<robotik::ForceTorqueSensor const*>(&p_sensor) != nullptr)
    {
        return "force_torque";
    }
    if (dynamic_cast<robotik::Microphone const*>(&p_sensor) != nullptr)
    {
        return "microphone";
    }
    return "sensor";
}

// ----------------------------------------------------------------------------
RK_API char const* rk_sensors(void* p_handle, int p_owner)
{
    return guarded<char const*>(nullptr, [&] {
        robotik::SensorSet const& sensors = robotOf(p_handle, p_owner).getSensors();
        nlohmann::json list = nlohmann::json::array();
        for (std::size_t i = 0; i < sensors.countDevices(); ++i)
        {
            list.push_back({ { "name", sensors[i].getName() },
                             { "type", sensorType(sensors[i]) } });
        }
        std::string& text = p_owner == RK_OWNER_SIMULATION
                                ? static_cast<rk_simulation*>(p_handle)->text
                                : sensorText();
        text = list.dump();
        return text.c_str();
    });
}

// ----------------------------------------------------------------------------
//! The picture of the camera @p p_name of @p p_robot, as rk_camera_frame
//! gives it; throws for an unknown name or a sensor that is not a camera.
// ----------------------------------------------------------------------------
static int copyFrame(robotik::Robot const& p_robot,
                     char const* p_name,
                     double* p_info,
                     uint8_t* p_out,
                     long long p_capacity)
{
    if (p_name == nullptr || p_info == nullptr)
    {
        fail("no camera name or no place for its size");
    }
    robotik::Sensor const* sensor = p_robot.getSensors().find(p_name);
    if (sensor == nullptr)
    {
        fail(std::string("the robot has no sensor '") + p_name + "'");
    }
    auto const* camera = dynamic_cast<robotik::Camera const*>(sensor);
    if (camera == nullptr)
    {
        fail(std::string("the sensor '") + p_name + "' is not a camera");
    }
    robotik::CameraFrame const& frame = camera->getFrame();
    robotik::Image const& rgb = frame.rgb;
    std::uint32_t const channels =
        rgb.getFormat() == robotik::PixelFormat::RGB8    ? 3U
        : rgb.getFormat() == robotik::PixelFormat::Gray8 ? 1U
                                                         : 0U;
    bool const has = frame.valid && !rgb.isEmpty() && channels != 0U;
    p_info[0] = has ? static_cast<double>(rgb.getWidth()) : 0.0;
    p_info[1] = has ? static_cast<double>(rgb.getHeight()) : 0.0;
    p_info[2] = has ? static_cast<double>(channels) : 0.0;
    p_info[3] = has ? frame.stamp.value() : 0.0;
    if (!has)
    {
        return 0;
    }
    auto const bytes = rgb.getBytes();
    if (p_out != nullptr && p_capacity >= static_cast<long long>(bytes.size()))
    {
        std::copy(bytes.begin(), bytes.end(), p_out);
    }
    return 1;
}

// ----------------------------------------------------------------------------
RK_API int rk_camera_frame(void* p_handle,
                           int p_owner,
                           char const* p_name,
                           double* p_info,
                           uint8_t* p_out,
                           long long p_capacity)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        return copyFrame(robotOf(p_handle, p_owner), p_name, p_info, p_out, p_capacity);
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_pool_camera_frame(rk_pool* p_pool,
                                int p_copy,
                                char const* p_name,
                                double* p_info,
                                uint8_t* p_out,
                                long long p_capacity)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        return copyFrame(need(p_pool).copy(p_copy).robot(), p_name, p_info, p_out, p_capacity);
    });
}

// ============================================================================
// The scene
// ============================================================================

// ----------------------------------------------------------------------------
RK_API rk_scene* rk_robot_scene(rk_robot* p_robot)
{
    return guarded<rk_scene*>(nullptr, [&] {
        rk_robot& robot = need(p_robot);
        if (!robot.scene)
        {
            robot.scene = std::make_unique<rk_scene>();
            robot.scene->world = &robot.standalone.getWorld();
        }
        return robot.scene.get();
    });
}

// ----------------------------------------------------------------------------
RK_API rk_scene* rk_simulation_scene(rk_simulation* p_sim)
{
    return guarded<rk_scene*>(nullptr, [&] {
        rk_simulation& sim = need(p_sim);
        if (!sim.scene)
        {
            sim.scene = std::make_unique<rk_scene>();
            sim.scene->world = &sim.standalone.getWorld();
        }
        return sim.scene.get();
    });
}

// ----------------------------------------------------------------------------
RK_API rk_scene* rk_pool_scene(rk_pool* p_pool, int p_copy)
{
    return guarded<rk_scene*>(nullptr, [&] {
        rk_pool& handle = need(p_pool);
        if (p_copy < 0 || static_cast<std::size_t>(p_copy) >= handle.pool->size())
        {
            fail("no copy " + std::to_string(p_copy) + " in a pool of " +
                 std::to_string(handle.pool->size()));
        }
        handle.scenes.resize(handle.pool->size());
        std::unique_ptr<rk_scene>& scene = handle.scenes[static_cast<std::size_t>(p_copy)];
        if (!scene)
        {
            scene = std::make_unique<rk_scene>();
            scene->world = &static_cast<ScenarioEnvironment&>(
                                handle.pool->environment(static_cast<std::size_t>(p_copy)))
                                .world();
        }
        return scene.get();
    });
}

// ----------------------------------------------------------------------------
RK_API char const* rk_scene_bodies(rk_scene* p_scene)
{
    return guarded<char const*>(nullptr, [&] {
        rk_scene& scene = need(p_scene);
        scene.text = listBodies(scene).dump();
        return scene.text.c_str();
    });
}

// ----------------------------------------------------------------------------
RK_API int rk_scene_poses(rk_scene* p_scene, double* p_out, int p_capacity)
{
    return guarded(static_cast<int>(RK_ERROR), [&]() -> int {
        rk_scene& scene = need(p_scene);
        if (p_out == nullptr && p_capacity > 0)
        {
            fail("no array for the poses");
        }
        return writePoses(scene, p_out, p_capacity);
    });
}
