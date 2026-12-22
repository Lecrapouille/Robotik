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
#include "RobotIK/Robot/Sensors/Imu.hpp"

#include <array>
#include <string>
#include <vector>

// ****************************************************************************
//! Joints of the policy, in its order, and the IMU that feeds it.
// ****************************************************************************
struct WalkBody
{
    std::vector<robotik::JointId> joints;
    //! Found once at setup; null when the robot has no such IMU (the drive
    //! then reports State::NoImu).
    robotik::Imu const* imu = nullptr;
};

// ****************************************************************************
//! Holds the default posture of the policy for a while: the robot
//! settles on its feet before walking. Writes @c p_ready (true once the
//! posture held for the duration): the (ready) predicate of the planner.
// ****************************************************************************
class StandSkill final: public robotik::Skill
{
public:

    StandSkill(WalkBody p_body,
               std::vector<double> p_posture,
               robotik::Seconds p_duration,
               bool& p_ready);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    //! Owned by the scenario logic (Cafe::ready).
    bool& m_ready;
    WalkBody m_body;
    std::vector<double> m_posture;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};

// ****************************************************************************
//! Runs the learned controller with a velocity command, for any skill that
//! moves the body (Walk, and the WalkTo / PickUp / Place of the cafe).
//!
//! The policy runs after each group of decimation physics steps, with the IMU
//! and the joint measurements as input; between two runs the motor loops hold
//! the targets. If the IMU is lost or reports a fall, update() brakes the
//! joints towards zero speed, as the LimX robot does, and returns the cause.
//!
//! Why a class apart from the skills: the policy keeps a history of its
//! observations. One drive, built at setup, keeps it across the planned
//! actions, so the gait goes on smoothly when one skill hands the body to the
//! next. Reset it at the start of an episode or of a timed walk only.
// ****************************************************************************
class WalkDrive
{
public:

    enum class State
    {
        Running,
        NoImu,
        Fallen
    };
    WalkDrive(WalkBody p_body, WalkPolicy& p_policy, robotik::Seconds p_period);
    //! Clears the history of the policy and its clock.
    void reset();
    //! Advances by one physics step with the command (clamped to the limits
    //! of the policy). Call it once per step from the skill that owns "body".
    State update(robotik::RobotContext& p_context,
                 robotik::Seconds p_dt,
                 robotik::PlanarVelocity const& p_command);

private:

    WalkBody m_body;
    WalkPolicy& m_policy;
    robotik::Seconds m_period;
    robotik::Seconds m_wait{};
    std::vector<double> m_positions;
    std::vector<double> m_velocities;
};

// ****************************************************************************
//! Walks with a velocity command for a while (forever when the duration is
//! not positive). A forward speed and a yaw rate draw a circle of radius
//! vx / yaw rate. The command is read at each policy run: a panel may change
//! it while the robot walks. Fails with no_imu_reading or fallen.
// ****************************************************************************
class WalkSkill final: public robotik::Skill
{
public:

    WalkSkill(WalkDrive& p_drive,
              robotik::PlanarVelocity const& p_command,
              robotik::Seconds p_duration);

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    WalkDrive& m_drive;
    //! Forward (m/s), lateral (m/s), yaw rate (rad/s), owned by the scenario logic.
    robotik::PlanarVelocity const& m_command;
    robotik::Seconds m_duration;
    robotik::Seconds m_elapsed{};
};
