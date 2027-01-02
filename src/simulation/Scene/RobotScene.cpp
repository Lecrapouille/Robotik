// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include "ModelFile.hpp"
#include "runtime/Robot/RuntimeInternals.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Robot/Sensors/RangeScanner.hpp"
#include "RobotIK/Simulation/Scene/Components/Objects.hpp"
#include "RobotIK/Simulation/Scene/Components/Robots.hpp"

#include "Compages/World/Import/UrdfLoader.hpp"
#include "Compages/World/World.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Depth-first search of an entity by name.
static compages::world::Entity findNamed(compages::world::Entity p_root,
                                         std::string_view p_name)
{
    if (!p_root || p_root.name() == p_name)
    {
        return p_root;
    }
    compages::world::Entity found;
    p_root.children(
        [&found, p_name](compages::world::Entity p_child)
        {
            if (!found)
            {
                found = findNamed(p_child, p_name);
            }
        });
    return found;
}

// -----------------------------------------------------------------------------
//! Converts a double vector to the float vector the scene stores.
static compages::Vector3f toFloat(Vector3 const& p_v)
{
    return { static_cast<float>(p_v.x),
             static_cast<float>(p_v.y),
             static_cast<float>(p_v.z) };
}

// -----------------------------------------------------------------------------
//! Converts a double quaternion to the float quaternion the scene stores.
static compages::Quatf toFloat(Quaternion const& p_q)
{
    return { static_cast<float>(p_q.w),
             static_cast<float>(p_q.x),
             static_cast<float>(p_q.y),
             static_cast<float>(p_q.z) };
}

// -----------------------------------------------------------------------------
//! Load a model into the world with the URDF loader of Compages: the links,
//! and what they look like as data, which a view draws.
static compages::world::Entity loadModel(compages::world::World& p_world,
                                         std::filesystem::path const& p_urdf)
{
    auto loaded = compages::world::loadUrdf(p_world, p_urdf);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    return loaded.value();
}

// -----------------------------------------------------------------------------
//! Parents the mount link of the tool on the flange link of the robot.
static void mountTool(compages::world::World& p_world,
                      compages::world::Entity p_robot,
                      ToolMount const& p_tool)
{
    compages::world::Entity const wrapper = loadModel(p_world, p_tool.urdf);
    compages::world::Entity const mount = findNamed(wrapper, p_tool.mount);
    compages::world::Entity const flange = findNamed(p_robot, p_tool.flange);
    if (!mount || !flange)
    {
        throw std::runtime_error("Tool '" + p_tool.urdf.string() +
                                 "' must hang from " + p_tool.flange + " by " +
                                 p_tool.mount);
    }
    if (!mount.setParent(flange))
    {
        throw std::runtime_error("Tool '" + p_tool.urdf.string() +
                                 "' could not be mounted on " + p_tool.flange);
    }
    // The loader's root only carries the Z-up to Y-up rotation. The mount
    // now hangs from the flange, which already lives in that frame.
    if (wrapper.id() != mount.id())
    {
        wrapper.destroy();
    }
}

// -----------------------------------------------------------------------------
//! Axis-aligned box of the world, for the ray test.
struct Box
{
    Vector3 low = Vector3::ZERO;
    Vector3 high = Vector3::ZERO;
};

// -----------------------------------------------------------------------------
//! Slab test: distance to an axis-aligned box, or infinity.
static double
hit(Box const& p_box, Vector3 const& p_origin, Vector3 const& p_dir)
{
    double near = 0.0;
    double far = std::numeric_limits<double>::infinity();
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        double const o = p_origin[axis];
        double const d = p_dir[axis];
        if (std::abs(d) < 1e-12)
        {
            if (o < p_box.low[axis] || o > p_box.high[axis])
            {
                return std::numeric_limits<double>::infinity();
            }
            continue;
        }
        double t0 = (p_box.low[axis] - o) / d;
        double t1 = (p_box.high[axis] - o) / d;
        if (t0 > t1)
        {
            std::swap(t0, t1);
        }
        near = std::max(near, t0);
        far = std::min(far, t1);
        if (near > far)
        {
            return std::numeric_limits<double>::infinity();
        }
    }
    return near;
}

// -----------------------------------------------------------------------------
RobotScene::RobotScene(compages::world::World& p_world, RobotRuntime& p_runtime)
    : m_world(p_world),
      m_runtime(p_runtime),
      m_root(loadModel(p_world, modelFile(p_runtime.robot().model()))),
      m_world_from_urdf(m_root.rotation())
{
    Robot::Model const& model = p_runtime.robot().model();
    m_root.add<ecs::RobotTag>();
    m_root.set(ecs::RobotIdentity{ model.name, modelFile(model) });
    if (hasTool(RuntimeInternals::toolMount(p_runtime)))
    {
        mountTool(p_world, m_root, RuntimeInternals::toolMount(p_runtime));
    }
    m_links.reserve(model.links.size());
    for (std::size_t i = 0; i < model.links.size(); ++i)
    {
        compages::world::Entity const link = findNamed(m_root, model.links[i]);
        if (!link)
        {
            throw std::runtime_error("Compages has no link '" + model.links[i] +
                                     "' for joint '" + model.joints[i] + "'");
        }
        m_links.push_back(link);
    }
    copyPose();
    m_world.update();
}

// -----------------------------------------------------------------------------
RobotScene::~RobotScene()
{
    SensorSet& sensors = m_runtime.sensors();
    for (std::size_t i = 0; i < m_bound; ++i)
    {
        if (auto* scanner = dynamic_cast<RangeScanner*>(&sensors[i]))
        {
            scanner->setObstacleQuery({});
        }
    }
}

// -----------------------------------------------------------------------------
Result<void> RobotScene::run(Seconds p_duration, Seconds p_dt)
{
    for (std::size_t left = countSteps(p_duration, p_dt); left > 0U; --left)
    {
        switch (step(p_dt))
        {
            case RobotRuntime::StepStatus::OK:
                break;
            case RobotRuntime::StepStatus::UNHEALTHY:
                return failure(std::string("the robot is lost: ") +
                               m_runtime.health().why);
            case RobotRuntime::StepStatus::INVALID_PERIOD:
                return failure("the time of a step must be positive");
            case RobotRuntime::StepStatus::NOT_ACTIVE:
                return failure("the robot is not active");
            case RobotRuntime::StepStatus::IN_CELL:
                return failure("the robot is in a cell: step the cell");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotScene::step(Seconds p_dt)
{
    auto const status = RuntimeInternals::move(m_runtime, p_dt);
    if (status != RobotRuntime::StepStatus::OK &&
        status != RobotRuntime::StepStatus::UNHEALTHY)
    {
        return status; // Refused: nothing moved, a view has nothing to draw.
    }
    followRobot();
    m_world.update();
    RuntimeInternals::sense(m_runtime);
    publishReadings();
    if (m_feed)
    {
        m_feed->step(m_runtime.time());
    }
    return status;
}

// -----------------------------------------------------------------------------
compages::world::Entity RobotScene::link(std::string_view p_name) const
{
    return findNamed(m_root, p_name);
}

// -----------------------------------------------------------------------------
void RobotScene::copyPose()
{
    publishJoints(m_runtime.robot().joints());
    BaseState const& base = m_runtime.trueBase();
    m_root.position(m_world_from_urdf * toFloat(base.pose.position))
        .rotation(m_world_from_urdf * toFloat(base.pose.rotation));
    m_root.set(base);
}

// -----------------------------------------------------------------------------
void RobotScene::followRobot()
{
    copyPose();
    // Plugins can add sensors after the scene is built, up to activation.
    SensorSet& sensors = m_runtime.sensors();
    for (; m_bound < sensors.countDevices(); ++m_bound)
    {
        if (auto* scanner = dynamic_cast<RangeScanner*>(&sensors[m_bound]))
        {
            scanner->setObstacleQuery(
                [this](
                    Vector3 const& p_origin, Vector3 const& p_dir, Length p_max)
                { return raycast(p_origin, p_dir, p_max); });
        }
    }
}

// -----------------------------------------------------------------------------
void RobotScene::publishJoints(JointSet const& p_joints) const
{
    for (JointId id = 0; id < p_joints.countJoints(); ++id)
    {
        compages::world::Entity link = m_links[id];
        if (auto* revolute = link.find<compages::world::RevoluteJoint>())
        {
            revolute->state.position.value = Radians(p_joints.position(id));
            revolute->state.velocity.value =
                AngularVelocity(p_joints.velocity(id));
            revolute->state.effort.value = Torque(p_joints.effort(id));
        }
        else if (auto* prismatic = link.find<compages::world::PrismaticJoint>())
        {
            prismatic->state.position.value = Length(p_joints.position(id));
            prismatic->state.velocity.value =
                LinearVelocity(p_joints.velocity(id));
            prismatic->state.effort.value = Force(p_joints.effort(id));
        }
    }
}

// -----------------------------------------------------------------------------
compages::world::Entity RobotScene::holderOf(Holder& p_holder,
                                             std::string const& p_link) const
{
    if (!p_holder.resolved)
    {
        p_holder.entity = p_link.empty() ? m_root : link(p_link);
        p_holder.resolved = true;
    }
    return p_holder.entity;
}

// -----------------------------------------------------------------------------
void RobotScene::publishReadings()
{
    SensorSet const& sensors = m_runtime.sensors();
    if (m_holders.size() != sensors.countDevices())
    {
        m_holders.resize(sensors.countDevices());
    }
    for (std::size_t i = 0; i < sensors.countDevices(); ++i)
    {
        Sensor const& sensor = sensors[i];
        Holder& holder = m_holders[i];
        // Set a reading only when it is new: a scan is copied once.
        auto publish = [&](auto const& p_reading, std::string const& p_link)
        {
            if (p_reading.sequence == 0 ||
                p_reading.sequence == holder.sequence)
            {
                return;
            }
            holder.sequence = p_reading.sequence;
            if (compages::world::Entity entity = holderOf(holder, p_link))
            {
                entity.set(p_reading);
            }
        };
        if (auto const* imu = dynamic_cast<Imu const*>(&sensor))
        {
            publish(imu->reading(), imu->config().parent);
        }
        else if (auto const* scanner =
                     dynamic_cast<RangeScanner const*>(&sensor))
        {
            publish(scanner->reading(), scanner->config().parent);
        }
        else if (auto const* ft =
                     dynamic_cast<ForceTorqueSensor const*>(&sensor))
        {
            publish(ft->reading(), ft->config().link);
        }
        else if (auto const* camera = dynamic_cast<Camera const*>(&sensor))
        {
            CameraFrame const& frame = camera->frame();
            CameraReading reading;
            static_cast<Measurement&>(reading) =
                static_cast<Measurement const&>(frame);
            reading.pose = frame.pose;
            reading.width = frame.intrinsics.width;
            reading.height = frame.intrinsics.height;
            publish(reading, camera->config().parent);
        }
    }
}

// -----------------------------------------------------------------------------
std::optional<Length> RobotScene::raycast(Vector3 const& p_origin,
                                          Vector3 const& p_direction,
                                          Length p_max) const
{
    double nearest = p_max.value();
    compages::Quatf const urdf_from_world = m_world_from_urdf.conjugate();
    // The cell leaves the transforms to their readers: the first ray of a
    // step computes them, the next ones find nothing to do.
    m_world.update();
    m_world.each<ecs::Shape>(
        [&](compages::world::Entity p_entity, ecs::Shape const& p_object)
        {
            if (p_entity.find<ecs::Decoration>() != nullptr)
            {
                return;
            }
            // Compages draws Y-up: back to the Z-up world of the ray.
            compages::Vector3f const center =
                urdf_from_world * p_entity.worldPosition();
            Vector3 const half(0.5 * p_object.size[0].value(),
                               0.5 * p_object.size[1].value(),
                               0.5 * p_object.size[2].value());
            Vector3 const c(static_cast<double>(center.x),
                            static_cast<double>(center.y),
                            static_cast<double>(center.z));
            nearest = std::min(
                nearest, hit({ c - half, c + half }, p_origin, p_direction));
        });
    if (nearest < p_max.value())
    {
        return Length(nearest);
    }
    return std::nullopt;
}

} // namespace robotik
