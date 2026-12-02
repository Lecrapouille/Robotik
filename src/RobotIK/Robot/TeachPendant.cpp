// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/TeachPendant.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>

namespace robotik
{

// ----------------------------------------------------------------------------
/// Keeps a joint command inside the limits of the joint, when it has some
/// (a wheel turns without limits).
/// @tparam Position @c Radians for a joint that turns, @c Length for one
///   that slides: the handle and the value have the same unit.
// ----------------------------------------------------------------------------
template <class Position>
static Position clampJoint(JointSet const& p_joints,
                           JointHandle<Position> p_joint,
                           Position p_value)
{
    JointLimits<Position> const limits = p_joints.getLimits(p_joint);
    return isBounded(limits) ? std::clamp(p_value, limits.lower, limits.upper)
                             : p_value;
}

// ----------------------------------------------------------------------------
/// Where a jog of @p_delta takes a joint: from its target (or from where it
/// is, when it is not driven in position), inside its limits.
// ----------------------------------------------------------------------------
template <class Position>
static Position jogged(JointSet const& p_joints,
                       JointHandle<Position> p_joint,
                       Position p_delta)
{
    Position const from(p_joints.getMode(p_joint.id) == JointMode::Position
                            ? p_joints.getTarget(p_joint.id)
                            : p_joints.getPosition(p_joint.id));
    return clampJoint(p_joints, p_joint, from + p_delta);
}

// ----------------------------------------------------------------------------
void TeachPendant::apply(Robot& p_robot, std::vector<double> const& p_positions)
{
    JointSet& joints = p_robot.getJoints();
    std::size_t const count =
        std::min(joints.countJoints(), p_positions.size());
    for (JointId id = 0; id < count; ++id)
    {
        if (joints.isPrismatic(id))
        {
            Prismatic const joint = joints.requirePrismatic(id);
            joints.moveTo(joint,
                          clampJoint(joints, joint, Length(p_positions[id])));
        }
        else
        {
            Revolute const joint = joints.requireRevolute(id);
            joints.moveTo(joint,
                          clampJoint(joints, joint, Radians(p_positions[id])));
        }
    }
}

// ----------------------------------------------------------------------------
bool TeachPendant::jogJoint(Robot& p_robot, Revolute p_joint, Radians p_delta)
{
    JointSet& joints = p_robot.getJoints();
    if (!p_joint || p_joint.id >= joints.countJoints())
    {
        m_error = "Unknown joint";
        return false;
    }
    joints.moveTo(p_joint, jogged(joints, p_joint, p_delta));
    m_error.clear();
    return true;
}

// ----------------------------------------------------------------------------
bool TeachPendant::jogJoint(Robot& p_robot, Prismatic p_joint, Length p_delta)
{
    JointSet& joints = p_robot.getJoints();
    if (!p_joint || p_joint.id >= joints.countJoints())
    {
        m_error = "Unknown joint";
        return false;
    }
    joints.moveTo(p_joint, jogged(joints, p_joint, p_delta));
    m_error.clear();
    return true;
}

// ----------------------------------------------------------------------------
std::string const& TeachPendant::getFrame(Robot const& p_robot) const
{
    return m_frame.empty() ? p_robot.getTool() : m_frame;
}

// ----------------------------------------------------------------------------
IkGoal TeachPendant::getJogGoal(Robot const& p_robot, bool p_rotation) const
{
    std::string const& moved = getFrame(p_robot);
    if (moved.empty() || p_robot.getKinematics().requireChainDofs(moved) >= 6U)
    {
        return IkGoal::Whole;
    }
    return p_rotation ? IkGoal::Orientation : IkGoal::Position;
}

// ----------------------------------------------------------------------------
std::array<bool, 6> TeachPendant::getJogAxes(Robot const& p_robot) const
{
    std::string const& moved = getFrame(p_robot);
    if (moved.empty())
    {
        return {};
    }
    // Position and Orientation give the same flags: each block alone.
    return p_robot.getKinematics().requireMovableAxes(
        moved,
        getJogGoal(p_robot, false) == IkGoal::Whole ? IkGoal::Whole
                                                    : IkGoal::Position);
}

// ----------------------------------------------------------------------------
bool TeachPendant::jogTool(Robot& p_robot,
                           Vector3m const& p_translation,
                           Vector3rad const& p_rotation)
{
    std::string const& moved = getFrame(p_robot);
    if (moved.empty())
    {
        m_error = "Robot has no tool frame";
        return false;
    }

    // The IK and the checks below work in plain numbers (m, rad).
    Vector3 const shift(p_translation.x.value(),
                        p_translation.y.value(),
                        p_translation.z.value());
    Vector3 const angles(
        p_rotation.x.value(), p_rotation.y.value(), p_rotation.z.value());
    Pose target = p_robot.requireFramePose(moved);
    target.position.x += shift.x;
    target.position.y += shift.y;
    target.position.z += shift.z;
    bool const turn =
        std::abs(angles.x) + std::abs(angles.y) + std::abs(angles.z) > 0.0;
    if (turn)
    {
        target.rotation =
            Quaternion::fromAngleAxis(p_rotation.x, Vector3(1.0, 0.0, 0.0)) *
            Quaternion::fromAngleAxis(p_rotation.y, Vector3(0.0, 1.0, 0.0)) *
            Quaternion::fromAngleAxis(p_rotation.z, Vector3(0.0, 0.0, 1.0)) *
            target.rotation;
    }

    IkGoal const goal = getJogGoal(p_robot, turn);
    if (goal != IkGoal::Whole)
    {
        // Few joints: the move goes to the closest point, so it must be
        // mostly along the asked axes.
        std::array<bool, 6> const axes = getJogAxes(p_robot);
        Vector3 const& asked = turn ? angles : shift;
        std::size_t const first = turn ? 3U : 0U;
        if ((asked.x != 0.0 && !axes[first]) ||
            (asked.y != 0.0 && !axes[first + 1U]) ||
            (asked.z != 0.0 && !axes[first + 2U]))
        {
            m_error = moved + " cannot move along this axis: its joints do "
                              "not allow it";
            return false;
        }
    }
    std::optional<std::vector<double>> const solution =
        p_robot.inverseKinematics(moved, target, goal);
    if (!solution)
    {
        m_error = moved +
                  " cannot reach this pose: its joints do not allow this move "
                  "(IK did not converge)";
        return false;
    }
    apply(p_robot, *solution);
    m_error.clear();
    return true;
}

// ----------------------------------------------------------------------------
std::size_t TeachPendant::record(Robot const& p_robot,
                                 std::string p_label,
                                 std::optional<Seconds> p_duration)
{
    JointWaypoint waypoint;
    waypoint.label = std::move(p_label);
    if (waypoint.label.empty())
    {
        waypoint.label = "wp " + std::to_string(m_trajectory.waypoints.size());
    }
    waypoint.posture = measurePosture(p_robot);
    waypoint.duration = p_duration;
    m_trajectory.waypoints.push_back(std::move(waypoint));
    m_error.clear();
    return m_trajectory.waypoints.size() - 1U;
}

// ----------------------------------------------------------------------------
void TeachPendant::erase(std::size_t p_index)
{
    if (p_index >= m_trajectory.waypoints.size())
    {
        return;
    }
    m_trajectory.waypoints.erase(m_trajectory.waypoints.begin() +
                                 static_cast<std::ptrdiff_t>(p_index));
}

// ----------------------------------------------------------------------------
void TeachPendant::clear()
{
    m_trajectory.waypoints.clear();
}

} // namespace robotik
