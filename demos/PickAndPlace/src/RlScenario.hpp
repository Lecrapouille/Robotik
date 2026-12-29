// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "PickPlaceControl.hpp"

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include <array>
#include <cstdint>

inline constexpr std::size_t RL_OBSERVATIONS = PICK_PLACE_OBSERVATIONS;
inline constexpr std::size_t RL_ACTIONS = PICK_PLACE_ACTIONS;

// ****************************************************************************
//! One rendered pick-and-place episode driven by the scripted policy.
//!
//! Same observation, action and reward as robotik-demo-pick-and-place-rl (see
//! PickPlaceControl.hpp). @c step stays empty: @ref act holds the action for
//! the control period itself, and a policy step from inside a simulation
//! step would recurse.
// ****************************************************************************
class RlScenario final: public robotik::ScenarioHooks
{
public:

    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    robotik::Status
    status(robotik::RobotContext const& /*p_context*/) const override;

    //! One policy action, or the pause before the next episode. The plugin
    //! calls it instead of a step of the host (it steps the cell itself), so
    //! the scenario logic has no per-step method.
    void playPolicy(robotik::SimulatedMission& p_mission, double p_dt);

    bool converged = true;
    float mix = 1.0F;
    bool repeat = true;
    int max_steps = 120;
    std::array<float, RL_OBSERVATIONS> observation{};
    std::array<float, RL_ACTIONS> action{};
    std::uint32_t steps = 0;
    float episode_return = 0.0F;
    std::uint32_t delivered = 0;
    std::uint32_t failed = 0;
    bool done = false;
    bool success = false;
    bool ready = false;

private:

    robotik::Random m_noise{ robotik::Seed{ 1 } };
    PickPlaceObservation m_observation;
    PickPlaceAction m_action;
    PickPlaceReward m_reward;
    double m_pause = 0.0;
};
