// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PolicySkills.hpp
//! What two robots that walk with a learned controller share (the humanoid and
//! the duck): stand on the feet, brake the joints, limit a command.
//!
//! @par Contract
//! - Errors: none; a joint of the list is found once at setup.
//! - Header only, as the other files of demos/common: each plugin compiles its
//!   copy.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <span>
#include <utility>
#include <vector>

namespace policy_support
{

// -----------------------------------------------------------------------------
//! Apply a brake that increases with speed, without pulling the joints towards
//! a fixed position. JointGains::velocity_kp uses kd. If the balance sensor is
//! lost, the robot settles towards the ground instead of holding a stiff
//! posture.
inline void damp(robotik::JointSet& p_joints,
                 std::span<robotik::JointId const> p_ids)
{
    for (robotik::JointId const id : p_ids)
    {
        p_joints.spin(id, 0.0);
    }
}

// -----------------------------------------------------------------------------
//! @return The command inside the limits that the policy was trained for, the
//!   same in both directions.
inline robotik::PlanarVelocity clamped(robotik::PlanarVelocity const& p_command,
                                       robotik::PlanarVelocity const& p_limit)
{
    robotik::PlanarVelocity command{};
    command.forward =
        std::clamp(p_command.forward, -p_limit.forward, p_limit.forward);
    command.lateral =
        std::clamp(p_command.lateral, -p_limit.lateral, p_limit.lateral);
    command.yaw = std::clamp(p_command.yaw, -p_limit.yaw, p_limit.yaw);
    return command;
}

} // namespace policy_support

// ****************************************************************************
//! Holds the default posture of the policy for a while: the robot settles on
//! its feet before it walks.
// ****************************************************************************
class StandSkill final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_joints Joints of the policy, in its order.
    //! @param p_posture Position of each one.
    //! @param p_duration How long to hold.
    //! @param p_ready Set to true at the end, for a scenario that waits for it
    //!   (it outlives the skill); may be null.
    StandSkill(std::vector<robotik::JointId> p_joints,
               std::vector<double> p_posture,
               robotik::Seconds p_duration,
               bool* p_ready = nullptr)
        : m_joints(std::move(p_joints)),
          m_posture(std::move(p_posture)),
          m_duration(p_duration),
          m_ready(p_ready)
    {
    }

    // -----------------------------------------------------------------------------
    void reset() override
    {
        m_elapsed = robotik::Seconds{};
    }

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override
    {
        robotik::JointSet& joints = p_context.robot.getJoints();
        for (std::size_t i = 0; i < m_joints.size(); ++i)
        {
            joints.moveTo(m_joints[i], m_posture[i]);
        }
        m_elapsed = m_elapsed + p_dt;
        bool const done = m_elapsed >= m_duration;
        if (m_ready != nullptr)
        {
            *m_ready = done;
        }
        return done ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
    }

    // -----------------------------------------------------------------------------
    void cancel(robotik::RobotContext& p_context) override
    {
        p_context.robot.getJoints().hold();
    }

private:

    std::vector<robotik::JointId> m_joints;
    std::vector<double> m_posture;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
    bool* m_ready;
};
