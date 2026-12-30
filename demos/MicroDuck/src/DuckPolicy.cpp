// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "DuckPolicy.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include "../../common/PolicyRuntime.hpp"

#include <algorithm>
#include <cstdint>
#include <stdexcept>

//! Width of the observation the official policies declare.
static constexpr int OBS_LEN = 61;
//! Servos the policy commands. The mouth is not one of them.
static constexpr int ACTION_LEN = 14;

//! Reads a YAML sequence of numbers of the expected length.

// ----------------------------------------------------------------------------
DuckContract DuckContract::load(std::filesystem::path const& p_path)
{
    robotik::Result<robotik::ConfigNode> loaded =
        robotik::ConfigNode::load(p_path);
    if (!loaded)
    {
        throw std::runtime_error(loaded.error());
    }
    robotik::ConfigNode const root = loaded.take();
    robotik::ConfigNode const& walk = root.at("walk");

    DuckContract contract;
    contract.joints = walk.strings("joints");
    std::size_t const count = contract.joints.size();
    if (count != ACTION_LEN)
    {
        throw std::runtime_error("walk.joints: the policy commands 14 servos");
    }
    contract.kp = policy_support::numbers(walk, "kp", count);
    contract.kd = policy_support::numbers(walk, "kd", count);
    contract.damping = policy_support::numbers(walk, "damping", count);
    contract.default_angle =
        policy_support::numbers(walk, "default_angle", count);
    contract.action_scale =
        policy_support::numbers(walk, "action_scale", count);
    contract.torque_limit =
        policy_support::numbers(walk, "torque_limit", count);
    contract.armature = policy_support::numbers(walk, "armature", count);
    contract.decimation = static_cast<int>(
        robotik::require(walk.number("decimation", contract.decimation)));
    contract.physics_step =
        robotik::require(walk.number("physics_step", contract.physics_step));
    int const observations = static_cast<int>(
        robotik::require(walk.number("observations", OBS_LEN)));
    if (observations != OBS_LEN)
    {
        throw std::runtime_error("walk.observations must be 61");
    }
    std::vector<double> const command =
        policy_support::numbers(walk, "max_command", 3U);
    contract.max_command = { robotik::LinearVelocity(command[0]),
                             robotik::LinearVelocity(command[1]),
                             robotik::AngularVelocity(command[2]) };
    return contract;
}

// ****************************************************************************

// ----------------------------------------------------------------------------
DuckPolicy::DuckPolicy(std::filesystem::path const& p_model,
                       DuckContract p_contract)
    : m_contract(std::move(p_contract))
{
    try
    {
        m_onnx = std::make_unique<policy_support::Session>(p_model,
                                                           "robotik_microduck");
        auto const in = m_onnx->getInputShape();
        auto const out = m_onnx->getOutputShape();
        if (in.size() != 2U || in.back() != OBS_LEN || out.size() != 2U ||
            out.back() != ACTION_LEN)
        {
            throw std::runtime_error("policy graph is not [1,61] -> [1,14]");
        }
    }
    catch (Ort::Exception const& e)
    {
        throw std::runtime_error("Duck policy '" + p_model.string() +
                                 "': " + e.what());
    }
    catch (std::runtime_error const& e)
    {
        throw std::runtime_error("Duck policy '" + p_model.string() +
                                 "': " + e.what());
    }
    std::size_t const count = m_contract.joints.size();
    m_observation.assign(OBS_LEN, 0.0F);
    m_actions.assign(count, 0.0F);
    m_targets.assign(m_contract.default_angle.begin(),
                     m_contract.default_angle.end());
}

DuckPolicy::~DuckPolicy() = default;

// ----------------------------------------------------------------------------
void DuckPolicy::reset()
{
    std::ranges::fill(m_actions, 0.0F);
    m_targets.assign(m_contract.default_angle.begin(),
                     m_contract.default_angle.end());
}

// ----------------------------------------------------------------------------
std::span<double const> DuckPolicy::act(DuckInput const& p_input)
{
    DuckContract const& c = m_contract;
    std::size_t const count = c.joints.size();
    // Gravity seen from the trunk: the policy reads the tilt from it.
    robotik::Vector3 const gravity =
        p_input.orientation.conjugate() * robotik::Vector3(0.0, 0.0, -1.0);
    robotik::Vector3 const& w = p_input.angular_velocity;

    std::size_t at = 0;
    auto put = [&](double p_value)
    { m_observation[at++] = static_cast<float>(p_value); };
    put(w.x);
    put(w.y);
    put(w.z);
    put(gravity.x);
    put(gravity.y);
    put(gravity.z);
    for (std::size_t i = 0; i < count; ++i)
    {
        put(p_input.positions[i] - c.default_angle[i]);
    }
    for (std::size_t i = 0; i < count; ++i)
    {
        put(p_input.velocities[i]);
    }
    for (float action : m_actions)
    {
        put(action);
    }
    for (double value : { p_input.command.forward.value(),
                          p_input.command.lateral.value(),
                          p_input.command.yaw.value() })
    {
        put(value);
    }
    // Head offsets, in the order of the training (neck_pitch, head_pitch,
    // head_yaw, head_roll); the body pose (6) stays zero.
    for (robotik::Radians angle : { p_input.head.neck_pitch,
                                    p_input.head.head_pitch,
                                    p_input.head.head_yaw,
                                    p_input.head.head_roll })
    {
        put(angle.value());
    }
    while (at < OBS_LEN)
    {
        put(0.0);
    }

    std::array<std::int64_t, 2> const shape{ 1, OBS_LEN };
    std::vector<Ort::Value> result = m_onnx->run(m_observation, shape);

    float const* const actions = result.front().GetTensorData<float>();
    for (std::size_t i = 0; i < count; ++i)
    {
        m_actions[i] = actions[i];
        m_targets[i] = static_cast<double>(m_actions[i]) * c.action_scale[i] +
                       c.default_angle[i];
    }
    return m_targets;
}
