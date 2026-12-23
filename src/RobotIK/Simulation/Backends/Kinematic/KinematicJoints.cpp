// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Backends/Kinematic/KinematicJoints.hpp"

namespace robotik
{

// -----------------------------------------------------------------------------
void KinematicJoints::attach(RobotIo& p_robot)
{
    m_positions.assign(p_robot.countJoints(), 0.0);
    m_velocities.assign(p_robot.countJoints(), 0.0);
    reset(p_robot);
}

// -----------------------------------------------------------------------------
void KinematicJoints::reset(RobotIo& p_robot)
{
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        m_positions[id] = p_robot.getPosition(id);
        m_velocities[id] = 0.0;
    }
}

// -----------------------------------------------------------------------------
void KinematicJoints::write(RobotIo& p_robot, Seconds p_dt) noexcept
{
    double const dt = p_dt.value();
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        double const before = m_positions[id];
        switch (p_robot.getMode(id))
        {
            case JointMode::Position:
            case JointMode::Track:
                m_positions[id] = p_robot.getTarget(id);
                break;
            case JointMode::Velocity:
                m_positions[id] += p_robot.getTarget(id) * dt;
                break;
            case JointMode::Effort:
            case JointMode::Disabled:
                break;
        }
        m_velocities[id] = dt > 0.0 ? (m_positions[id] - before) / dt : 0.0;
    }
}

// -----------------------------------------------------------------------------
void KinematicJoints::read(RobotIo& p_robot) noexcept
{
    for (JointId id = 0; id < p_robot.countJoints(); ++id)
    {
        if (p_robot.isPrismatic(id))
        {
            p_robot.measureJoint(Prismatic{ id },
                                 Length(m_positions[id]),
                                 LinearVelocity(m_velocities[id]));
        }
        else
        {
            p_robot.measureJoint(Revolute{ id },
                                 Radians(m_positions[id]),
                                 AngularVelocity(m_velocities[id]));
        }
    }
}

} // namespace robotik
