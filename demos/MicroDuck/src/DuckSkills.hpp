// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "DuckPolicy.hpp"

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <array>
#include <string>
#include <vector>

// ****************************************************************************
//! Joints of the policy, in its order, and the IMU that feeds it.
// ****************************************************************************
struct DuckBody
{
    std::vector<robotik::JointId> joints;
    std::string imu;
};

// ****************************************************************************
//! Holds the home posture of the policy for a while: the duck settles
//! on its feet before walking.
// ****************************************************************************
class StandSkill final: public robotik::Skill
{
public:

    StandSkill(DuckBody p_body,
               std::vector<double> p_posture,
               robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    DuckBody m_body;
    std::vector<double> m_posture;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

// ****************************************************************************
//! Walks with a velocity command for a while (forever when the
//! duration is not positive). The command is read at each policy run: a panel
//! may change it while the duck walks.
//!
//! The policy runs every decimation physics steps on the IMU and the joint
//! encoders; between two runs the joint PD loops hold its targets. A tilt
//! does not fail the skill: this policy was trained to stand back up. The
//! skill fails only when the IMU is lost, and then leaves the joints in
//! damping mode.
// ****************************************************************************
class WalkSkill final: public robotik::Skill
{
public:

    WalkSkill(DuckBody p_body,
              DuckPolicy& p_policy,
              robotik::PlanarVelocity const& p_command,
              DuckHead const& p_head,
              robotik::Seconds p_duration,
              robotik::Seconds p_period);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    DuckBody m_body;
    DuckPolicy& m_policy;
    //! Forward (m/s), lateral (m/s), yaw rate (rad/s), owned by the scenario logic.
    robotik::PlanarVelocity const& m_command;
    //! Head offsets, owned by the scenario logic.
    DuckHead const& m_head;
    robotik::Seconds m_duration;
    //! Time between two policy runs.
    robotik::Seconds m_period;
    robotik::Seconds m_elapsed{};
    robotik::Seconds m_wait{};
    std::vector<double> m_positions;
    std::vector<double> m_velocities;
};
