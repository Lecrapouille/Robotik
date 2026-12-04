// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Sensors/ForceTorqueSensor.hpp"

#include "RobotIK/Robot/RobotRuntime.hpp"

namespace robotik
{

// -----------------------------------------------------------------------------
ForceTorqueSensor::ForceTorqueSensor(std::string p_name,
                                     ForceTorqueDesc p_config)
    : Sensor(std::move(p_name), p_config.frequency),
      m_config(std::move(p_config))
{
    m_readings.setLatency(m_config.latency);
}

// -----------------------------------------------------------------------------
void ForceTorqueSensor::restart()
{
    m_resolved = false;
    m_readings.clear();
}

// -----------------------------------------------------------------------------
void ForceTorqueSensor::deliver(Seconds p_now)
{
    if (!m_readings.advance(p_now))
    {
        return;
    }
    if (compages::world::Entity holder = m_holder)
    {
        holder.set(m_readings.getCurrent());
    }
}

// -----------------------------------------------------------------------------
bool ForceTorqueSensor::sample(RobotRuntime const& p_robot, Seconds p_now)
{
    PhysicsWorld const* physics = p_robot.getPhysics();
    if (physics == nullptr)
    {
        return false;
    }
    std::optional<Wrench> const wrench = physics->wrench(m_config.link);
    if (!wrench)
    {
        return false;
    }

    ForceTorqueReading reading;
    reading.stamp = p_now;
    reading.frame = m_config.link;
    reading.sequence = countSamples() + 1U;
    reading.valid = true;
    reading.wrench.force = withUnit<Force>(
        applyNoise(m_config.force, plain(wrench->force), m_random));
    reading.wrench.torque = withUnit<Torque>(
        applyNoise(m_config.torque, plain(wrench->torque), m_random));
    m_readings.push(p_now, std::move(reading));
    if (!m_resolved)
    {
        m_holder = p_robot.getLink(m_config.link);
        m_resolved = true;
    }
    return true;
}

} // namespace robotik
