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
    : TypedSensor(std::move(p_name), p_config.frequency, p_config.latency),
      m_config(std::move(p_config))
{
}

// -----------------------------------------------------------------------------
void ForceTorqueSensor::shape(ForceTorqueReading& p_reading) const
{
    p_reading.frame = m_config.link;
}

// -----------------------------------------------------------------------------
bool ForceTorqueSensor::simulate(RobotRuntime const& p_robot,
                                 ForceTorqueReading& p_reading) noexcept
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
    p_reading.wrench.force = withUnit<Force>(
        applyNoise(m_config.force, plain(wrench->force), m_random));
    p_reading.wrench.torque = withUnit<Torque>(
        applyNoise(m_config.torque, plain(wrench->torque), m_random));
    return true;
}

} // namespace robotik
