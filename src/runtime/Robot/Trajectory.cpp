// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Trajectory.hpp"

#include "RobotIK/Robot/Robot.hpp"
#include "runtime/Robot/JointValues.hpp"

namespace robotik
{

// ----------------------------------------------------------------------------
std::size_t countWaypoints(Trajectory const& p_trajectory)
{
    return std::visit([](auto const& p_path) noexcept
                      { return p_path.waypoints.size(); },
                      p_trajectory);
}

// ----------------------------------------------------------------------------
std::vector<Pose> toPoses(CartesianTrajectory const& p_trajectory)
{
    std::vector<Pose> poses;
    poses.reserve(p_trajectory.waypoints.size());
    for (CartesianWaypoint const& waypoint : p_trajectory.waypoints)
    {
        poses.push_back(waypoint.pose);
    }
    return poses;
}

// ----------------------------------------------------------------------------
JointPosture measurePosture(Robot const& p_robot)
{
    JointSet const& joints = p_robot.getJoints();
    return postureOf(joints, joints.getPositions());
}

// ----------------------------------------------------------------------------
//! Name of a waypoint in an error: its label, else its index.
// ----------------------------------------------------------------------------
static std::string nameOf(std::string const& p_label, std::size_t p_index)
{
    return p_label.empty() ? "waypoint " + std::to_string(p_index)
                           : "waypoint '" + p_label + "'";
}

// ----------------------------------------------------------------------------
Result<CartesianTrajectory> toCartesian(Robot const& p_robot,
                                        JointTrajectory const& p_trajectory,
                                        std::string const& p_tool_frame)
{
    std::string const& link =
        p_tool_frame.empty() ? p_robot.getTool() : p_tool_frame;
    if (link.empty() || !p_robot.getKinematics().hasFrame(link))
    {
        return failure("robot '" + p_robot.getId() + "' has no link '" + link +
                       "'");
    }
    CartesianTrajectory result;
    result.frame = p_robot.getId();
    result.tool_frame = p_tool_frame;
    // A joint not named keeps its value of the waypoint before.
    JointPosture reached = measurePosture(p_robot);
    for (std::size_t i = 0; i < p_trajectory.waypoints.size(); ++i)
    {
        JointWaypoint const& waypoint = p_trajectory.waypoints[i];
        ROBOTIK_TRY(within(nameOf(waypoint.label, i),
                           toValues(p_robot, waypoint.posture)));
        for (auto const& [name, angle] : waypoint.posture.angles)
        {
            reached.angles[name] = angle;
        }
        for (auto const& [name, length] : waypoint.posture.lengths)
        {
            reached.lengths[name] = length;
        }
        result.waypoints.push_back(
            CartesianWaypoint{ waypoint.label,
                               p_robot.requireFramePose(link, reached),
                               reached,
                               waypoint.duration });
    }
    return result;
}

// ----------------------------------------------------------------------------
Result<JointTrajectory> toJoint(Robot const& p_robot,
                                CartesianTrajectory const& p_trajectory)
{
    if (p_trajectory.frame != p_robot.getId())
    {
        return failure("the poses are in the frame '" + p_trajectory.frame +
                       "', not in the base of robot '" + p_robot.getId() +
                       "': move them there first (Mission::requireTrajectory)");
    }
    std::string const& link = p_trajectory.tool_frame.empty()
                                  ? p_robot.getTool()
                                  : p_trajectory.tool_frame;
    if (link.empty() || !p_robot.getKinematics().hasFrame(link))
    {
        return failure("robot '" + p_robot.getId() + "' has no link '" + link +
                       "'");
    }
    JointSet const& joints = p_robot.getJoints();
    JointTrajectory result;
    JointPosture previous = measurePosture(p_robot);
    for (std::size_t i = 0; i < p_trajectory.waypoints.size(); ++i)
    {
        CartesianWaypoint const& waypoint = p_trajectory.waypoints[i];
        JointPosture const& seed = waypoint.seed ? *waypoint.seed : previous;
        ROBOTIK_TRY(within(nameOf(waypoint.label, i) + " seed",
                           toValues(p_robot, seed)));
        std::optional<std::vector<double>> const solution =
            p_robot.inverseKinematics(link, waypoint.pose, seed);
        if (!solution)
        {
            return failure(nameOf(waypoint.label, i) + ": " + link +
                           " cannot reach this pose (IK did not converge)");
        }
        JointPosture posture = postureOf(joints, *solution);
        previous = posture;
        result.waypoints.push_back(JointWaypoint{
            waypoint.label, std::move(posture), waypoint.duration });
    }
    return result;
}

} // namespace robotik
