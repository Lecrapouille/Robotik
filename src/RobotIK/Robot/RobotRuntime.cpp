// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotRuntime.hpp"

#include "RobotIK/Robot/Kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
RobotRuntime::~RobotRuntime() = default;

// -----------------------------------------------------------------------------
//! The joint loops of a joint set, for @ref RobotIo::control.
static void controlJoints(void* p_joints, Seconds p_dt)
{
    static_cast<JointSet*>(p_joints)->control(p_dt);
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::reserve()
{
    if (m_stage != Stage::CONFIGURED)
    {
        return {};
    }
    // A lost link fails every actuator at most once: no growth in the cycle.
    m_health_failed.reserve(m_robot.m_actuators.countDevices());
    m_motion_meter.reserve(m_robot.m_joints.countJoints());
    // The sensors find their links now: a sample searches no name.
    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        ROBOTIK_TRY(m_robot.m_sensors[i].prepare(*this));
    }
    m_stage = Stage::PREPARED;
    return {};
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
void RobotRuntime::release()
{
    std::vector<ResourceId>().swap(m_health_failed);
    m_stage = Stage::CONFIGURED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::plug(std::unique_ptr<RobotBackend> p_backend)
{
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
void RobotRuntime::holdPosture(JointPosture const& p_posture)
{
    JointSet& joints = m_robot.m_joints;
    for (auto const& [name, angle] : p_posture.angles)
    {
        JointId const id = joints.find(name);
        joints.setHome(id, angle.value());
        joints.place(id, angle.value());
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        JointId const id = joints.find(name);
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
