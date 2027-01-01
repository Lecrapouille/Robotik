// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <atomic>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
std::string const& robotIdOf(Robot const& p_robot)
{
    return p_robot.id();
}

// -----------------------------------------------------------------------------
//! A serial number never given before in this process (0 is "no robot").
static std::uint64_t nextSerial()
{
    static std::atomic<std::uint64_t> s_last{ 0 };
    return ++s_last;
}

// -----------------------------------------------------------------------------
Robot::Robot(Urdf const& p_urdf,
             ToolMount const& p_tool,
             std::shared_ptr<ResourceManager> p_resources)
    : m_kinematics(p_urdf, p_tool),
      m_resources(p_resources ? std::move(p_resources)
                              : std::make_shared<ResourceManager>()),
      m_sensors(*this, *m_resources),
      m_actuators(*this, *m_resources),
      m_serial(nextSerial())
{
}

Robot::~Robot() = default;

// -----------------------------------------------------------------------------
Pose Robot::poseFrom(BaseState const& p_base, LinkRef const& p_link) const
{
    return p_link.m_frame == LinkRef::BASE
               ? p_base.pose
               : p_base.pose * m_kinematics.framePose(p_link.m_frame);
}

// -----------------------------------------------------------------------------
std::vector<double> Robot::jointsOf(std::span<double const> p_q) const
{
    std::vector<double> targets(m_joints.countJoints());
    for (JointId id = 0; id < m_joints.countJoints(); ++id)
    {
        int const index = m_model.q_indices[id];
        targets[id] = index >= 0 ? p_q[static_cast<std::size_t>(index)]
                                 : m_joints.position(id);
    }
    return targets;
}

// -----------------------------------------------------------------------------
Result<std::vector<double>>
Robot::configurationAt(JointPosture const& p_posture, bool p_all_known) const
{
    std::span<double const> const measured = m_kinematics.configuration();
    std::vector<double> q(measured.begin(), measured.end());
    auto set = [&](std::string const& p_name,
                   double p_value,
                   bool p_slides) -> Result<void>
    {
        JointId const id = m_joints.find(p_name);
        if (id == NO_JOINT)
        {
            if (p_all_known)
            {
                return failure("Robot '" + m_id + "': unknown joint " + p_name);
            }
            return success();
        }
        if (m_joints.isPrismatic(id) != p_slides)
        {
            return failure("Joint '" + p_name +
                           (p_slides ? "' turns: give it Radians"
                                     : "' slides: give it a Length"));
        }
        if (int const index = m_model.q_indices[id]; index >= 0)
        {
            q[static_cast<std::size_t>(index)] = p_value;
        }
        return success();
    };
    for (auto const& [name, angle] : p_posture.angles)
    {
        ROBOTIK_TRY(set(name, angle.value(), false));
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        ROBOTIK_TRY(set(name, length.value(), true));
    }
    return q;
}

// -----------------------------------------------------------------------------
std::vector<JointId> Robot::chainJoints(std::size_t p_frame) const
{
    std::vector<int> const axes = m_kinematics.chainAxes(p_frame);
    std::vector<JointId> joints;
    for (JointId id = 0; id < m_joints.countJoints(); ++id)
    {
        int const index = m_model.v_indices[id];
        if (index >= 0 && std::ranges::binary_search(axes, index))
        {
            joints.push_back(id);
        }
    }
    return joints;
}

// -----------------------------------------------------------------------------
std::optional<std::vector<double>>
Robot::inverseKinematics(std::string const& p_frame,
                         Pose const& p_target,
                         IkGoal p_goal) const
{
    auto solution = m_kinematics.solveIK(
        p_frame, p_target, m_kinematics.configuration(), p_goal);
    if (!solution)
    {
        return std::nullopt;
    }
    return jointsOf(*solution);
}

// -----------------------------------------------------------------------------
std::optional<std::vector<double>>
Robot::solveFrom(std::string const& p_frame,
                 Pose const& p_target,
                 std::span<double const> p_seed,
                 IkGoal p_goal) const
{
    auto solution = m_kinematics.solveIK(p_frame, p_target, p_seed, p_goal);
    if (!solution)
    {
        return std::nullopt;
    }
    return jointsOf(*solution);
}

// -----------------------------------------------------------------------------
void Robot::updateKinematics()
{
    std::span<double> q = m_kinematics.configuration();
    std::span<double> v = m_kinematics.velocity();
    for (JointId id = 0; id < m_joints.countJoints(); ++id)
    {
        if (int const index = m_model.q_indices[id]; index >= 0)
        {
            q[static_cast<std::size_t>(index)] = m_joints.position(id);
        }
        if (int const index = m_model.v_indices[id]; index >= 0)
        {
            v[static_cast<std::size_t>(index)] = m_joints.velocity(id);
        }
    }
    m_kinematics.updateKinematics();
}

} // namespace robotik
