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

#include <algorithm>
#include <cmath>
#include <span>

namespace robotik
{

// ----------------------------------------------------------------------------
//! Joint values of a posture by joint id; an error names an unknown joint.
// ----------------------------------------------------------------------------
static Result<std::vector<std::pair<JointId, double>>>
resolve(Robot const& p_robot, JointPosture const& p_posture)
{
    JointSet const& joints = p_robot.getJoints();
    std::vector<std::pair<JointId, double>> values;
    for (auto const& [name, angle] : p_posture.angles)
    {
        JointId const id = joints.find(name);
        if (id == NO_JOINT || joints.isPrismatic(id))
        {
            return failure("robot '" + p_robot.getId() +
                           "' has no turning joint " + name);
        }
        values.emplace_back(id, angle.value());
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        JointId const id = joints.find(name);
        if (id == NO_JOINT || !joints.isPrismatic(id))
        {
            return failure("robot '" + p_robot.getId() +
                           "' has no sliding joint " + name);
        }
        values.emplace_back(id, length.value());
    }
    return values;
}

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
void TrajectoryPlayer::fail(std::string p_error)
{
    m_playing = false;
    m_cursor = -1;
    m_error = std::move(p_error);
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::prepare(Robot const& p_robot, Trajectory p_trajectory)
{
    m_targets.clear();
    m_seeds.clear();
    m_link.clear();
    if (countWaypoints(p_trajectory) == 0U)
    {
        fail("No waypoint");
        return false;
    }
    if (auto const* joint = std::get_if<JointTrajectory>(&p_trajectory))
    {
        for (JointWaypoint const& waypoint : joint->waypoints)
        {
            auto values = resolve(p_robot, waypoint.posture);
            if (!values)
            {
                fail(values.error());
                return false;
            }
            m_targets.push_back(values.take());
        }
    }
    else
    {
        auto const& path = std::get<CartesianTrajectory>(p_trajectory);
        if (path.frame != p_robot.getId())
        {
            fail("The poses are in the frame '" + path.frame +
                 "', not in the base of robot '" + p_robot.getId() + "'");
            return false;
        }
        m_link = path.tool_frame.empty() ? p_robot.getTool() : path.tool_frame;
        if (m_link.empty() || !p_robot.getKinematics().hasFrame(m_link))
        {
            fail("Robot '" + p_robot.getId() + "' has no link '" + m_link +
                 "'");
            return false;
        }
        for (CartesianWaypoint const& waypoint : path.waypoints)
        {
            std::vector<std::pair<JointId, double>> seed;
            if (waypoint.seed)
            {
                auto values = resolve(p_robot, *waypoint.seed);
                if (!values)
                {
                    fail(values.error());
                    return false;
                }
                seed = values.take();
            }
            m_seeds.push_back(std::move(seed));
        }
    }
    m_trajectory = std::move(p_trajectory);
    m_error.clear();
    return true;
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
            auto motion = planLinearMove(p_robot,
                                         from,
                                         m_link,
                                         waypoint.pose,
                                         limitsOf(joints),
                                         std::max(asked.value_or(MIN_DURATION), MIN_DURATION));
            if (!motion)
            {
                return failure(m_link + " cannot follow the straight line to waypoint " +
                               std::to_string(p_index) + ": " + motion.error());
            }
            takeEnd(motion.value(), p_from);
            return motion;
        }
        std::vector<double> seed = p_from;
        for (auto const& [id, value] : m_seeds[p_index])
        {
            seed[id] = value;
        }
        if (!solve(p_robot, waypoint.pose, seed, goal))
        {
            return failure(m_link + " cannot reach waypoint " + std::to_string(p_index) +
                           " (IK did not converge)");
        }
    }
    // A joint move, under the limits of each joint.
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        goal[id] = joints.isPrismatic(id)
                       ? detail::clampJoint(joints, joints.requirePrismatic(id), Length(goal[id]))
                             .value()
                       : detail::clampJoint(joints, joints.requireRevolute(id), Radians(goal[id]))
                             .value();
    }
    auto motion = planJointMove(joints,
                                from,
                                goal,
                                limitsOf(joints),
                                std::max(asked.value_or(MIN_DURATION), MIN_DURATION));
    if (!motion)
    {
        return failure("cannot move to waypoint " + std::to_string(p_index) + ": " +
                       motion.error());
    }
    takeEnd(motion.value(), p_from);
    return motion;
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::planMoves(Robot const& p_robot, std::vector<std::size_t> p_order)
{
    // Each move starts where the one before ends; the first where the robot
    // is commanded now.
    std::vector<double> at = command(p_robot);
    std::vector<Motion> moves;
    moves.reserve(p_order.size());
    for (std::size_t const index : p_order)
    {
        auto motion = plan(p_robot, index, at);
        if (!motion)
        {
            fail(motion.error());
            return false;
        }
        moves.push_back(motion.take());
    }
    m_moves = std::move(moves);
    m_order = std::move(p_order);
    m_move = 0U;
    m_time = Seconds(0.0);
    m_cursor = static_cast<int>(m_order[0]);
    (void)m_player.replace(std::move(m_moves[0]));
    return true;
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::play(Robot& p_robot,
                            Trajectory p_trajectory,
                            bool p_loop)
{
    if (!prepare(p_robot, std::move(p_trajectory)))
    {
        return false;
    }
    // Every move is planned now: the replay finds no error on its way and
    // plans nothing in the cycle. A loop adds the move from the last
    // waypoint back to the first.
    std::size_t const count = countWaypoints(m_trajectory);
    std::vector<std::size_t> order(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        order[i] = i;
    }
    if (p_loop)
    {
        order.push_back(0U);
    }
    m_loop = p_loop;
    m_sequence = true;
    m_playing = planMoves(p_robot, std::move(order));
    return m_playing;
}

// ----------------------------------------------------------------------------
bool TrajectoryPlayer::goTo(Robot& p_robot,
                            Trajectory p_trajectory,
                            std::size_t p_index)
{
    if (p_index >= countWaypoints(p_trajectory))
    {
        fail("No such waypoint");
        return false;
    }
    if (!prepare(p_robot, std::move(p_trajectory)))
    {
        return false;
    }
    m_loop = false;
    m_sequence = false;
    m_playing = planMoves(p_robot, { p_index });
    return m_playing;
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
