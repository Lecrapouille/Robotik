// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/TrajectoryPlayer.hpp"

#include "JointCommands.hpp"

#include "RobotIK/Robot/Motion/MotionPlanning.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "runtime/Robot/JointValues.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <span>

namespace robotik
{

// ----------------------------------------------------------------------------
std::vector<double> TrajectoryPlayer::command(Robot const& p_robot) const
{
    JointSet const& joints = p_robot.getJoints();
    std::vector<double> values(joints.countJoints());
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        values[id] = isPositionMode(joints.getMode(id))
                         ? joints.getTarget(id)
                         : joints.getPosition(id);
    }
    return values;
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::solve(Robot const& p_robot,
                             Pose const& p_pose,
                             std::vector<double> const& p_from,
                             std::vector<double>& p_result) const
{
    Robot::Model const& model = p_robot.getModel();
    std::span<double const> const measured =
        p_robot.getKinematics().getConfiguration();
    std::vector<double> q(measured.begin(), measured.end());
    for (std::size_t id = 0; id < p_from.size() && id < model.q_indices.size();
         ++id)
    {
        if (int const index = model.q_indices[id]; index >= 0)
        {
            q[static_cast<std::size_t>(index)] = p_from[id];
        }
    }
    std::optional<std::vector<double>> const solution =
        p_robot.getKinematics().solveIK(m_link, p_pose, q);
    if (!solution)
    {
        return false;
    }
    p_result = p_from;
    for (std::size_t id = 0;
         id < p_result.size() && id < model.q_indices.size();
         ++id)
    {
        if (int const index = model.q_indices[id]; index >= 0)
        {
            p_result[id] = (*solution)[static_cast<std::size_t>(index)];
        }
    }
    return true;
}

// ----------------------------------------------------------------------------
Result<void> TrajectoryPlayer::prepare(Robot const& p_robot,
                                       Trajectory p_trajectory)
{
    m_targets.clear();
    m_seeds.clear();
    m_link.clear();
    if (countWaypoints(p_trajectory) == 0U)
    {
        return failure("No waypoint");
    }
    if (auto const* joint = std::get_if<JointTrajectory>(&p_trajectory))
    {
        for (JointWaypoint const& waypoint : joint->waypoints)
        {
            ROBOTIK_TRY_LET(values, toValues(p_robot, waypoint.posture));
            m_targets.push_back(std::move(values));
        }
    }
    else
    {
        auto const& path = std::get<CartesianTrajectory>(p_trajectory);
        if (path.frame != p_robot.getId())
        {
            return failure("The poses are in the frame '" + path.frame +
                           "', not in the base of robot '" + p_robot.getId() +
                           "'");
        }
        m_link = path.tool_frame.empty() ? p_robot.getTool() : path.tool_frame;
        if (m_link.empty() || !p_robot.getKinematics().hasFrame(m_link))
        {
            return failure("Robot '" + p_robot.getId() + "' has no link '" +
                           m_link + "'");
        }
        for (CartesianWaypoint const& waypoint : path.waypoints)
        {
            ROBOTIK_TRY_LET(
                seed,
                toValues(p_robot, waypoint.seed.value_or(JointPosture{})));
            m_seeds.push_back(std::move(seed));
        }
    }
    m_trajectory = std::move(p_trajectory);
    m_error.clear();
    return success();
}

// ----------------------------------------------------------------------------
//! Writes into @p p_joints (all the joints, by id) the last row of
//! @p p_motion: where the move leaves the joints it drives.
// ----------------------------------------------------------------------------
static void takeEnd(Motion const& p_motion, std::vector<double>& p_joints)
{
    std::size_t const last = (countSamples(p_motion) - 1U) * p_motion.joints;
    for (std::size_t column = 0; column < p_motion.ids.size(); ++column)
    {
        p_joints[p_motion.ids[column]] = p_motion.positions[last + column];
    }
}

// ----------------------------------------------------------------------------
Result<Motion> TrajectoryPlayer::plan(Robot const& p_robot,
                                      std::size_t p_index,
                                      std::vector<double>& p_from) const
{
    JointSet const& joints = p_robot.getJoints();
    MotionState from;
    from.position = p_from;
    from.velocity.assign(p_from.size(), 0.0);
    from.acceleration.assign(p_from.size(), 0.0);
    std::vector<double> goal = p_from;
    std::optional<Seconds> asked;
    if (auto const* joint = std::get_if<JointTrajectory>(&m_trajectory))
    {
        // A joint not named keeps the value it has before the move.
        for (auto const& [id, value] : m_targets[p_index])
        {
            goal[id] = value;
        }
        asked = joint->waypoints[p_index].duration;
    }
    else
    {
        auto const& path = std::get<CartesianTrajectory>(m_trajectory);
        CartesianWaypoint const& waypoint = path.waypoints[p_index];
        asked = waypoint.duration;
        if (path.path == CartesianTrajectory::Path::Linear)
        {
            ROBOTIK_TRY_LET(
                motion,
                within(m_link +
                           " cannot follow the straight line to waypoint " +
                           std::to_string(p_index),
                       planLinearMove(p_robot,
                                      from,
                                      m_link,
                                      waypoint.pose,
                                      limitsOf(joints),
                                      std::max(asked.value_or(MIN_DURATION),
                                               MIN_DURATION))));
            takeEnd(motion, p_from);
            return motion;
        }
        std::vector<double> seed = p_from;
        for (auto const& [id, value] : m_seeds[p_index])
        {
            seed[id] = value;
        }
        if (!solve(p_robot, waypoint.pose, seed, goal))
        {
            return failure(m_link + " cannot reach waypoint " +
                           std::to_string(p_index) + " (IK did not converge)");
        }
    }
    // A joint move, under the limits of each joint.
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        goal[id] =
            joints.isPrismatic(id)
                ? detail::clampJoint(
                      joints, joints.requirePrismatic(id), Length(goal[id]))
                      .value()
                : detail::clampJoint(
                      joints, joints.requireRevolute(id), Radians(goal[id]))
                      .value();
    }
    ROBOTIK_TRY_LET(motion,
                    within("cannot move to waypoint " + std::to_string(p_index),
                           planJointMove(joints,
                                         from,
                                         goal,
                                         limitsOf(joints),
                                         std::max(asked.value_or(MIN_DURATION),
                                                  MIN_DURATION))));
    takeEnd(motion, p_from);
    return motion;
}

// ----------------------------------------------------------------------------
Result<void> TrajectoryPlayer::planMoves(Robot const& p_robot,
                                         std::vector<std::size_t> p_order)
{
    // Each move starts where the one before ends; the first where the robot
    // is commanded now.
    std::vector<double> at = command(p_robot);
    std::vector<Motion> moves;
    moves.reserve(p_order.size());
    for (std::size_t const index : p_order)
    {
        ROBOTIK_TRY_LET(motion, plan(p_robot, index, at));
        moves.push_back(std::move(motion));
    }
    m_moves = std::move(moves);
    m_order = std::move(p_order);
    m_move = 0U;
    m_time = Seconds(0.0);
    m_cursor = static_cast<int>(m_order[0]);
    (void)m_player.replace(std::move(m_moves[0]));
    return success();
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::start(Result<void> const& p_ready)
{
    m_playing = static_cast<bool>(p_ready);
    if (!m_playing)
    {
        m_cursor = -1;
        m_error = p_ready.error();
    }
    return m_playing;
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::play(Robot& p_robot,
                            Trajectory p_trajectory,
                            bool p_loop)
{
    // Every move is planned now: the replay finds no error on its way and
    // plans nothing in the cycle. A loop adds the move from the last
    // waypoint back to the first.
    std::vector<std::size_t> order(countWaypoints(p_trajectory));
    std::iota(order.begin(), order.end(), 0U);
    if (p_loop)
    {
        order.push_back(0U);
    }
    Result<void> ready = prepare(p_robot, std::move(p_trajectory));
    if (ready)
    {
        m_loop = p_loop;
        m_sequence = true;
        ready = planMoves(p_robot, std::move(order));
    }
    return start(ready);
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::goTo(Robot& p_robot,
                            Trajectory p_trajectory,
                            std::size_t p_index)
{
    Result<void> ready = p_index < countWaypoints(p_trajectory)
                             ? prepare(p_robot, std::move(p_trajectory))
                             : failure("No such waypoint");
    if (ready)
    {
        m_loop = false;
        m_sequence = false;
        ready = planMoves(p_robot, { p_index });
    }
    return start(ready);
}

// ----------------------------------------------------------------------------
void TrajectoryPlayer::stop(Robot& p_robot)
{
    m_playing = false;
    m_cursor = -1;
    p_robot.getJoints().hold();
}

// ----------------------------------------------------------------------------
void TrajectoryPlayer::update(Robot& p_robot, Seconds p_dt)
{
    if (!m_playing)
    {
        return;
    }
    m_time += p_dt;
    m_player.update(p_robot.getJoints(), p_dt);
    if (m_time + Seconds(1e-12) < m_player.getMotion().duration)
    {
        return;
    }
    std::size_t next = m_move + 1U;
    if (!m_sequence || (next == m_moves.size() && !m_loop))
    {
        m_playing = false;
        m_cursor = -1;
        return;
    }
    if (next == m_moves.size())
    {
        // After the move back to the first waypoint, on to the second.
        next = 1U;
    }
    m_time = Seconds(0.0);
    if (next == m_move)
    {
        return; // One waypoint in a loop: the robot stays on it.
    }
    // Switched, not copied: no allocation in the cycle.
    m_moves[m_move] = m_player.replace(std::move(m_moves[next]));
    m_move = next;
    m_cursor = static_cast<int>(m_order[m_move]);
}

} // namespace robotik
