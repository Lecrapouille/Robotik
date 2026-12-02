// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "WalkPolicy.hpp"

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <array>
#include <string>
#include <vector>

// ****************************************************************************
/// Joints of the policy, in its order, and the IMU that feeds it.
// ****************************************************************************
struct WalkBody
{
    std::vector<robotik::JointId> joints;
    std::string imu;
};

// ****************************************************************************
/// Holds the default posture of the policy for a while: the robot
/// settles on its feet before walking.
// ****************************************************************************
class StandSkill final: public robotik::Skill
{
public:

    StandSkill(WalkBody p_body,
               std::vector<double> p_posture,
               robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    WalkBody m_body;
    std::vector<double> m_posture;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

// ****************************************************************************
/// Walks with a velocity command for a while (forever when the
/// duration is not positive). A forward speed and a yaw rate draw a circle of
/// radius vx / yaw rate. The command is read at each policy run: a panel may
/// change it while the robot walks.
///
/// Run the learned controller after each group of decimation physics steps. Use
/// the balance sensor and joint measurements as input. Between controller runs,
/// the motor loops hold the targets. If the sensor is lost or reports a fall,
/// fail the skill and brake the joints towards zero speed, as the LimX robot
/// does.
// ****************************************************************************
class WalkSkill final: public robotik::Skill
{
public:

    WalkSkill(WalkBody p_body,
              WalkPolicy& p_policy,
              robotik::PlanarVelocity const& p_command,
              robotik::Seconds p_duration,
              robotik::Seconds p_period);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    WalkBody m_body;
    WalkPolicy& m_policy;
    /// Forward (m/s), lateral (m/s), yaw rate (rad/s), owned by the scenario logic.
    robotik::PlanarVelocity const& m_command;
    robotik::Seconds m_duration;
    /// Time between two policy runs.
    robotik::Seconds m_period;
    robotik::Seconds m_elapsed{};
    robotik::Seconds m_wait{};
    std::vector<double> m_positions;
    std::vector<double> m_velocities;
};
