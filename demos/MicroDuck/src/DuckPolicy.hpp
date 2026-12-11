// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "DuckDriver.hpp"

#include "RobotIK/Common/Math.hpp"

#include <array>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace policy_support
{
class Session;
}

// ****************************************************************************
//! What the walking policy expects, read from walk.yaml (written by
//! prepare_assets.py). One entry per servo, in the order of the policy.
//! The mouth is not in this model: the training body has 14 servos.
// ****************************************************************************
struct DuckContract
{
    std::vector<std::string> joints;
    std::vector<double> kp;
    //! Motor resistance to changes in position error. When zero, @ref damping
    //! provides the resistance to speed.
    std::vector<double> kd;
    //! Joint resistance proportional to speed (N·m·s/rad), applied by MuJoCo
    //! rather than the motor position loop.
    std::vector<double> damping;
    std::vector<double> default_angle;
    std::vector<double> action_scale;
    std::vector<double> torque_limit;
    std::vector<double> armature;
    //! Physics steps per policy step.
    int decimation = 4;
    //! Physics interval in seconds. Run the learned controller after decimation
    //! intervals, at 1 / (decimation * physics_step) Hz.
    double physics_step = 0.005;
    //! Largest |vx| (m/s), |vy| (m/s), |yaw rate| (rad/s).
    robotik::PlanarVelocity max_command{ robotik::LinearVelocity(0.4),
                                         robotik::LinearVelocity(0.3),
                                         robotik::AngularVelocity(1.0) };

    //! @throws std::runtime_error on a missing or inconsistent field.
    [[nodiscard]] static DuckContract load(std::filesystem::path const& p_path);
};

// ****************************************************************************
//! What the robot measures, as the policy wants it.
// ****************************************************************************
struct DuckInput
{
    //! IMU attitude in the world frame.
    robotik::Quaternion orientation;
    //! IMU angular velocity in the trunk frame (rad/s).
    robotik::Vector3 angular_velocity = robotik::Vector3::ZERO;
    //! Command: forward (m/s), lateral (m/s), yaw rate (rad/s).
    robotik::PlanarVelocity command{};
    //! Head offsets from the home posture.
    DuckHead head{};
    //! Joint positions and velocities, policy order.
    std::span<double const> positions;
    std::span<double const> velocities;
};

// ****************************************************************************
//! Microduck walking policy (ONNX, 14 servos): one observation in,
//! joint position offsets out. Plain C++ over ONNX Runtime; it knows nothing
//! of the simulation.
//!
//! The 61 input values follow the order in duck-control obs.rs:
//! - gyroscope: 3 values; gravity direction in robot coordinates: 3;
//! - joint position minus home position: 14; joint speed: 14;
//! - previous action: 14; movement command: 3;
//! - head: 4 zeros; body: 6 zeros, for x, y, z, roll, pitch and yaw.
//! For joint i, the target is action_i * action_scale_i + default_angle_i.
// ****************************************************************************
class DuckPolicy
{
public:

    //! @throws std::runtime_error if the model or its contract cannot be read.
    DuckPolicy(std::filesystem::path const& p_model, DuckContract p_contract);
    ~DuckPolicy();

    [[nodiscard]] DuckContract const& contract() const
    {
        return m_contract;
    }

    //! Forgets the previous action (new episode).
    void reset();

    //! Runs the network once and returns one target per joint (rad).
    [[nodiscard]] std::span<double const> act(DuckInput const& p_input);

private:

    std::unique_ptr<policy_support::Session> m_onnx;
    DuckContract m_contract;
    std::vector<float> m_observation;
    std::vector<float> m_actions;
    std::vector<double> m_targets;
};
