// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ReachLogic.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

// -----------------------------------------------------------------------------
void ReachLogic::reset(robotik::SimulatedMission& p_mission,
                       robotik::Seed /*p_seed*/)
{
    robotik::Robot& robot = p_mission.cell().robot();

    // The tool frame is "tcp" when a tool is mounted, "tool0" otherwise.
    // Find it once here: act() runs at every step and must not search names.
    m_tool = robot.requireLink(robot.getTool());
    robotik::Pose const start = robot.getFramePose(m_tool);
    m_target = start;
    m_target.position.x += 0.03;

    // Inverse kinematics: no answer when the pose is out of reach.
    m_solution = robot.inverseKinematics(robot.getTool(), m_target);
    m_error = robotik::distance(start, m_target);
}

// -----------------------------------------------------------------------------
void ReachLogic::act(robotik::RobotContext& p_context,
                     robotik::Seconds /*p_dt*/)
{
    robotik::Robot& robot = p_context.robot;
    if (m_solution)
    {
        robot.getJoints().moveTo(*m_solution);
    }
    m_error = robotik::distance(robot.getFramePose(m_tool), m_target);
}

// -----------------------------------------------------------------------------
void ReachLogic::measure(robotik::SimulatedMission const& /*p_mission*/,
                         robotik::Metrics& p_metrics) const
{
    p_metrics.set("reach.error", m_error.value());
}

// -----------------------------------------------------------------------------
robotik::Status
ReachLogic::status(robotik::RobotContext const& /*p_context*/) const
{
    using namespace robotik::literals;
    if (!m_solution)
    {
        return robotik::Status::FAILURE;
    }
    return m_error < 0.005_m ? robotik::Status::SUCCESS
                             : robotik::Status::RUNNING;
}
