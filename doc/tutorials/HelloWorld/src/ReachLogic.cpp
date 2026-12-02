// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ReachLogic.hpp"

#include "RobotIK/Mission/Mission.hpp"

#include <cmath>
#include <optional>

/// Distance between two poses.
static double distance(robotik::Pose const& p_from, robotik::Pose const& p_to)
{
    double const dx = p_from.position.x - p_to.position.x;
    double const dy = p_from.position.y - p_to.position.y;
    double const dz = p_from.position.z - p_to.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void ReachLogic::reset(robotik::Mission& p_mission, robotik::Seed /*p_seed*/)
{
    robotik::Robot& robot = p_mission.cell().robot();

    // The tool frame is "tcp" when a tool is mounted, "tool0" otherwise.
    robotik::Pose const start = robot.requireFramePose(robot.getTool());
    m_target = start;
    m_target.position.x += 0.03;

    // Inverse kinematics: no answer when the pose is out of reach.
    std::optional<std::vector<double>> const solution =
        robot.inverseKinematics(robot.getTool(), m_target);
    m_solution = solution ? *solution : std::vector<double>{};
    m_error = distance(start, m_target);
}

void ReachLogic::act(robotik::RobotContext& p_context,
                     robotik::Seconds /*p_dt*/)
{
    robotik::Robot& robot = p_context.robot;
    robotik::JointSet& joints = robot.getJoints();
    for (robotik::JointId id = 0;
         id < joints.countJoints() && id < m_solution.size();
         ++id)
    {
        joints.moveTo(id, m_solution[id]);
    }
    m_error = distance(robot.requireFramePose(robot.getTool()), m_target);
}

void ReachLogic::measure(robotik::Mission const& /*p_mission*/,
                         robotik::Metrics& p_metrics) const
{
    p_metrics.set("reach.error", m_error);
}

robotik::Status
ReachLogic::status(robotik::RobotContext const& /*p_context*/) const
{
    if (m_solution.empty())
    {
        return robotik::Status::FAILURE;
    }
    return m_error < 0.005 ? robotik::Status::SUCCESS
                           : robotik::Status::RUNNING;
}
