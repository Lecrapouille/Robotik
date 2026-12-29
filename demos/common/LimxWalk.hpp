// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LimxWalk.hpp
//! Makes the LimX HU_D04_01 humanoid stand and walk with its trained policy,
//! for any plugin that uses the pack robotik.limx (HumanoidWalk today).
//!
//! The policy (walk.onnx) and what it expects (walk.yaml: joints, gains,
//! scales) are made by prepare_assets.py of HumanoidWalk from the LimX
//! repositories. @ref WalkDrive runs the policy at its own period inside
//! the skill that owns the joints; @ref StandSkill holds the default
//! posture; @ref WalkSkill walks at a commanded velocity. Nothing here knows
//! a scenario: the café of HumanoidWalk builds its skills on top.
//!
//! @par Contract
//! - Expects: a plugin linked with ONNX Runtime (ROBOTIK_ONNXRUNTIME), the
//!   joints of the policy found once at setup (@ref WalkBody).
//! - Errors: a missing or inconsistent walk.yaml or walk.onnx throws
//!   std::runtime_error at setup; a fall or a lost IMU is a skill failure.
//! - Limits: the policy commands every joint, the head too: a skill that
//!   moves the head must not run while the robot walks.
//! - Header only, as the other files of demos/common: each plugin compiles
//!   its copy.
// ****************************************************************************

#pragma once

#include "PolicyRuntime.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Imu.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace limx_walk_detail
{

//! Gravity along the IMU z axis above which the robot lies down (upright: -1).
inline constexpr double FALLEN_GRAVITY_Z = -0.5;

// -----------------------------------------------------------------------------
//! Clamps a value to a symmetric bound and returns it as float.
inline float clip(double p_value, double p_bound)
{
    return static_cast<float>(std::clamp(p_value, -p_bound, p_bound));
}

// -----------------------------------------------------------------------------
//! Apply a brake that increases with speed, without pulling the joints towards
//! a fixed position. JointGains::velocity_kp uses kd. If the balance sensor is
//! lost, the robot settles towards the ground instead of holding a stiff
//! posture.
inline void damp(robotik::JointSet& p_joints,
                 std::vector<robotik::JointId> const& p_ids)
{
    for (robotik::JointId const id : p_ids)
    {
        p_joints.spin(id, 0.0);
    }
}

} // namespace limx_walk_detail

// ****************************************************************************
//! What the walking policy expects, read from walk.yaml (written by
//! prepare_assets.py from the LimX deployment config). One entry per joint,
//! in the order of the policy.
// ****************************************************************************
struct WalkContract
{
    std::vector<std::string> joints;
    std::vector<double> kp;
    std::vector<double> kd;
    std::vector<double> default_angle;
    std::vector<double> action_scale;
    std::vector<double> torque_limit;
    std::vector<double> armature;
    //! Physics steps per policy step.
    int decimation = 10;
    //! Observations stacked at the policy input, newest first.
    int history = 5;
    int observations = 102;
    double clip_observations = 100.0;
    double clip_actions = 100.0;
    double scale_ang_vel = 0.25;
    double scale_dof_pos = 1.0;
    double scale_dof_vel = 0.05;
    //! Largest |vx| (m/s), |vy| (m/s), |yaw rate| (rad/s).
    robotik::PlanarVelocity max_command{ robotik::LinearVelocity(0.5),
                                         robotik::LinearVelocity(0.3),
                                         robotik::AngularVelocity(0.5) };

    //! @throws std::runtime_error on a missing or inconsistent field.
    [[nodiscard]] static WalkContract load(std::filesystem::path const& p_path);
};

// ****************************************************************************
//! What the robot measures, as the policy wants it.
// ****************************************************************************
struct WalkInput
{
    //! IMU attitude in the world frame.
    robotik::Quaternion orientation;
    //! IMU angular velocity in the IMU frame (rad/s).
    robotik::Vector3 angular_velocity = robotik::Vector3::ZERO;
    //! Command: forward (m/s), lateral (m/s), yaw rate (rad/s).
    robotik::PlanarVelocity command{};
    //! Joint positions and velocities, policy order.
    std::span<double const> positions;
    std::span<double const> velocities;
};

// ****************************************************************************
//! LimX walking policy (ONNX, 31 joints): observation history in,
//! joint position targets out. Plain C++ over ONNX Runtime; it knows nothing
//! of the simulation.
//!
//! Observation (102): angular velocity, projected gravity, command, joint
//! positions minus the default posture, joint velocities, last actions.
//! Target of joint i: action_i * action_scale_i + default_angle_i.
// ****************************************************************************
class WalkPolicy
{
public:

    //! @throws std::runtime_error if the model or its contract cannot be read.
    WalkPolicy(std::filesystem::path const& p_model, WalkContract p_contract);
    ~WalkPolicy();

    [[nodiscard]] WalkContract const& contract() const
    {
        return m_contract;
    }

    //! Forgets the history and the last actions (new episode).
    void reset();

    //! Runs the network once and returns one target per joint (rad).
    [[nodiscard]] std::span<double const> act(WalkInput const& p_input);

private:

    void observe(WalkInput const& p_input);

    std::unique_ptr<policy_support::Session> m_onnx;
    WalkContract m_contract;
    std::vector<float> m_observation;
    std::vector<float> m_history;
    std::vector<float> m_actions;
    std::vector<double> m_targets;
    bool m_fresh = true;
};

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

// ----------------------------------------------------------------------------
inline WalkContract WalkContract::load(std::filesystem::path const& p_path)
{
    robotik::Result<robotik::ConfigNode> loaded =
        robotik::ConfigNode::load(p_path);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    robotik::ConfigNode const root = loaded.take();
    robotik::ConfigNode const& walk = root.at("walk");

    WalkContract contract;
    contract.joints = walk.strings("joints");
    std::size_t const count = contract.joints.size();
    contract.kp = policy_support::numbers(walk, "kp", count);
    contract.kd = policy_support::numbers(walk, "kd", count);
    contract.default_angle =
        policy_support::numbers(walk, "default_angle", count);
    contract.action_scale =
        policy_support::numbers(walk, "action_scale", count);
    contract.torque_limit =
        policy_support::numbers(walk, "torque_limit", count);
    contract.armature = policy_support::numbers(walk, "armature", count);
    contract.decimation = static_cast<int>(
        robotik::require(walk.number("decimation", contract.decimation)));
    contract.history = static_cast<int>(
        robotik::require(walk.number("history", contract.history)));
    contract.observations = static_cast<int>(
        robotik::require(walk.number("observations", contract.observations)));
    contract.clip_observations = robotik::require(
        walk.number("clip_observations", contract.clip_observations));
    contract.clip_actions =
        robotik::require(walk.number("clip_actions", contract.clip_actions));
    contract.scale_ang_vel =
        robotik::require(walk.number("scale_ang_vel", contract.scale_ang_vel));
    contract.scale_dof_pos =
        robotik::require(walk.number("scale_dof_pos", contract.scale_dof_pos));
    contract.scale_dof_vel =
        robotik::require(walk.number("scale_dof_vel", contract.scale_dof_vel));
    std::vector<double> const command =
        policy_support::numbers(walk, "max_command", 3U);
    contract.max_command = { robotik::LinearVelocity(command[0]),
                             robotik::LinearVelocity(command[1]),
                             robotik::AngularVelocity(command[2]) };

    if (contract.observations != static_cast<int>(9U + 3U * count))
    {
        throw std::runtime_error("walk.observations must be 9 + 3 x joints");
    }
    return contract;
}

// ****************************************************************************

// ----------------------------------------------------------------------------
inline WalkPolicy::WalkPolicy(std::filesystem::path const& p_model,
                              WalkContract p_contract)
    : m_contract(std::move(p_contract))
{
    try
    {
        m_onnx = std::make_unique<policy_support::Session>(
            p_model, "robotik_humanoid_walk");
    }
    catch (Ort::Exception const& e)
    {
        throw std::runtime_error("Walk policy '" + p_model.string() +
                                 "': " + e.what());
    }
    std::size_t const count = m_contract.joints.size();
    m_observation.reserve(static_cast<std::size_t>(m_contract.observations));
    m_history.assign(
        static_cast<std::size_t>(m_contract.history * m_contract.observations),
        0.0F);
    m_actions.assign(count, 0.0F);
    m_targets.assign(m_contract.default_angle.begin(),
                     m_contract.default_angle.end());
}

inline WalkPolicy::~WalkPolicy() = default;

// ----------------------------------------------------------------------------
inline void WalkPolicy::reset()
{
    std::ranges::fill(m_history, 0.0F);
    std::ranges::fill(m_actions, 0.0F);
    m_targets.assign(m_contract.default_angle.begin(),
                     m_contract.default_angle.end());
    m_fresh = true;
}

// ----------------------------------------------------------------------------
inline void WalkPolicy::observe(WalkInput const& p_input)
{
    WalkContract const& c = m_contract;
    std::size_t const count = c.joints.size();
    std::size_t const size = static_cast<std::size_t>(c.observations);
    // Reuse the scratch space reserved for this model at load time.
    auto& obs = m_observation;
    obs.clear();

    // Gravity seen from the IMU: the policy reads the tilt from it.
    robotik::Vector3 const gravity =
        p_input.orientation.conjugate() * robotik::Vector3(0.0, 0.0, -1.0);
    robotik::Vector3 const& w = p_input.angular_velocity;
    for (double v : { w.x, w.y, w.z })
    {
        obs.push_back(
            limx_walk_detail::clip(v * c.scale_ang_vel, c.clip_observations));
    }
    for (double v : { gravity.x, gravity.y, gravity.z })
    {
        obs.push_back(limx_walk_detail::clip(v, c.clip_observations));
    }
    for (double v : { p_input.command.forward.value(),
                      p_input.command.lateral.value(),
                      p_input.command.yaw.value() })
    {
        obs.push_back(limx_walk_detail::clip(v, c.clip_observations));
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        obs.push_back(limx_walk_detail::clip(
            (p_input.positions[i] - c.default_angle[i]) * c.scale_dof_pos,
            c.clip_observations));
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        obs.push_back(limx_walk_detail::clip(
            p_input.velocities[i] * c.scale_dof_vel, c.clip_observations));
    }
    obs.insert(obs.end(), m_actions.begin(), m_actions.end());

    // Newest first. The first observation fills the whole history.
    if (m_fresh)
    {
        for (std::size_t k = 0; k < static_cast<std::size_t>(c.history); ++k)
        {
            std::ranges::copy(obs,
                              m_history.begin() + static_cast<long>(k * size));
        }
        m_fresh = false;
        return;
    }
    std::copy_backward(m_history.begin(),
                       m_history.end() - static_cast<long>(size),
                       m_history.end());
    std::ranges::copy(obs, m_history.begin());
}

// ----------------------------------------------------------------------------
inline std::span<double const> WalkPolicy::act(WalkInput const& p_input)
{
    WalkContract const& c = m_contract;
    observe(p_input);

    std::array<int64_t, 2> const shape{
        1, static_cast<int64_t>(m_history.size())
    };
    std::vector<Ort::Value> result = m_onnx->run(m_history, shape);

    float const* const actions = result.front().GetTensorData<float>();
    for (std::size_t i = 0; i < m_actions.size(); ++i)
    {
        m_actions[i] = limx_walk_detail::clip(actions[i], c.clip_actions);
        m_targets[i] = static_cast<double>(m_actions[i]) * c.action_scale[i] +
                       c.default_angle[i];
    }
    return m_targets;
}

// -----------------------------------------------------------------------------
// ****************************************************************************
inline StandSkill::StandSkill(WalkBody p_body,
                              std::vector<double> p_posture,
                              robotik::Seconds p_duration,
                              bool& p_ready)
    : m_ready(p_ready),
      m_body(std::move(p_body)),
      m_posture(std::move(p_posture)),
      m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
inline void StandSkill::reset()
{
    m_elapsed = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
inline robotik::Status StandSkill::tick(robotik::RobotContext& p_context,
                                        robotik::Seconds p_dt)
{
    robotik::JointSet& joints = p_context.robot.getJoints();
    for (std::size_t i = 0; i < m_body.joints.size(); ++i)
    {
        joints.moveTo(m_body.joints[i], m_posture[i]);
    }
    m_elapsed = m_elapsed + p_dt;
    m_ready = m_elapsed >= m_duration;
    return m_ready ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
inline void StandSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}

// -----------------------------------------------------------------------------
// ****************************************************************************
inline WalkDrive::WalkDrive(WalkBody p_body,
                            WalkPolicy& p_policy,
                            robotik::Seconds p_period)
    : m_body(std::move(p_body)),
      m_policy(p_policy),
      m_period(p_period),
      m_positions(m_body.joints.size()),
      m_velocities(m_body.joints.size())
{
}

// -----------------------------------------------------------------------------
inline void WalkDrive::reset()
{
    m_policy.reset();
    m_wait = robotik::Seconds{};
}

// -----------------------------------------------------------------------------
inline WalkDrive::State
WalkDrive::update(robotik::RobotContext& p_context,
                  robotik::Seconds p_dt,
                  robotik::PlanarVelocity const& p_command)
{
    robotik::Robot& robot = p_context.robot;
    auto const* imu = m_body.imu;
    if (imu == nullptr || !imu->getReading().valid)
    {
        limx_walk_detail::damp(robot.getJoints(), m_body.joints);
        return State::NoImu;
    }
    robotik::ImuReading const& reading = imu->getReading();
    robotik::Vector3 const gravity =
        reading.orientation.conjugate() * robotik::Vector3(0.0, 0.0, -1.0);
    if (gravity.z > limx_walk_detail::FALLEN_GRAVITY_Z)
    {
        limx_walk_detail::damp(robot.getJoints(), m_body.joints);
        return State::Fallen;
    }

    // Check the IMU every step, but sample joints and run the network
    // only at the policy rate. Carry any fractional overrun to the next step.
    m_wait = m_wait - p_dt;
    if (m_wait.value() <= 1e-9)
    {
        m_wait = m_wait + m_period;
        robotik::JointSet& joints = robot.getJoints();
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            m_positions[i] = joints.getPosition(m_body.joints[i]);
            m_velocities[i] = joints.getVelocity(m_body.joints[i]);
        }
        robotik::PlanarVelocity command{};
        robotik::PlanarVelocity const& limit = m_policy.contract().max_command;
        command.forward =
            std::clamp(p_command.forward, -limit.forward, limit.forward);
        command.lateral =
            std::clamp(p_command.lateral, -limit.lateral, limit.lateral);
        command.yaw = std::clamp(p_command.yaw, -limit.yaw, limit.yaw);
        WalkInput const input{ reading.orientation,
                               robotik::plain(reading.angular_velocity),
                               command,
                               m_positions,
                               m_velocities };
        std::span<double const> const targets = m_policy.act(input);
        for (std::size_t i = 0; i < m_body.joints.size(); ++i)
        {
            joints.moveTo(m_body.joints[i], targets[i]);
        }
    }

    return State::Running;
}

// -----------------------------------------------------------------------------
inline WalkSkill::WalkSkill(WalkDrive& p_drive,
                            robotik::PlanarVelocity const& p_command,
                            robotik::Seconds p_duration)
    : m_drive(p_drive), m_command(p_command), m_duration(p_duration)
{
}

// -----------------------------------------------------------------------------
inline void WalkSkill::reset()
{
    m_drive.reset();
    m_elapsed = {};
}

// -----------------------------------------------------------------------------
inline robotik::Status WalkSkill::tick(robotik::RobotContext& p_context,
                                       robotik::Seconds p_dt)
{
    auto const state = m_drive.update(p_context, p_dt, m_command);
    if (state == WalkDrive::State::NoImu)
    {
        return fail("no_imu_reading", "the IMU gives no valid reading");
    }
    if (state == WalkDrive::State::Fallen)
    {
        return fail("fallen", "the body is tilted too much: the robot fell");
    }
    m_elapsed = m_elapsed + p_dt;
    bool const done = m_duration.value() > 0.0 && m_elapsed >= m_duration;
    return done ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
inline void WalkSkill::cancel(robotik::RobotContext& p_context)
{
    p_context.robot.getJoints().hold();
}
