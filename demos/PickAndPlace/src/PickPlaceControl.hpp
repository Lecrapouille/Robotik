// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PickPlaceControl.hpp
//! Provides the measurements, commands and score for the pick-and-place
//! learning task. The plugin shows one episode with graphics.
//! robotik-demo-pick-and-place-rl runs several worlds without windows. Scripted
//! controllers use the same task settings.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Simulation/Learning/SimulationEnvironment.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <cstdint>
#include <span>

// Random → converged: one action (Simulator) or 8 episodes (CLI --train).
inline constexpr float PICK_PLACE_TRAIN_STEP = 1.0F / 400.0F;
inline constexpr std::uint32_t PICK_PLACE_TRAIN_EPISODES = 8;

namespace robotik
{
class JointGroup;
class VacuumGripper;
class SimulatedCell;
class SimulatedMission;
} // namespace robotik

inline constexpr std::size_t PICK_PLACE_OBSERVATIONS = 16;
inline constexpr std::size_t PICK_PLACE_ACTIONS = 4;
inline constexpr char const* PICK_PLACE_CUBE = "red_cube";
inline constexpr char const* PICK_PLACE_BOX = "box";
//! An action is held for this long (ten physics steps of 0.01 s).
inline constexpr double PICK_PLACE_CONTROL_PERIOD_S = 0.1;
inline constexpr double PICK_PLACE_PHYSICS_STEP_S = 0.01;

// Episodes start with the suction cup pointing down above the table.
inline robotik::Vector3 const PICK_PLACE_READY{ 0.40, 0.0, 0.25 };
// Ry(pi): the natural wrist of the 6-axis arm.
inline robotik::Quaternion const PICK_PLACE_DOWN{ 0.0, 0.0, 1.0, 0.0 };

void readyPosture(robotik::RobotRuntime& p_robot,
                  robotik::VacuumGripper const& p_gripper,
                  robotik::Vector3 const& p_tip = PICK_PLACE_READY);

//! The cube rests in the box and the cup let it go (ground truth).
[[nodiscard]] bool cubeInBox(robotik::SimulatedCell const& p_cell,
                             robotik::VacuumGripper const& p_gripper);

// ****************************************************************************
//! Cup tip, believed cube and box, their offset, cup state, progress.
//! The positions are the robot's beliefs (beliefs, base frame). Only the
//! @c delivered flag reads the ground truth: it is marked privileged.
// ****************************************************************************
class PickPlaceObservation final: public robotik::ObservationBuilder
{
public:

    [[nodiscard]] robotik::Space space() const override;
    void setup(robotik::SimulatedMission& p_mission) override;
    //! The episode starts with one look at the scene (runs with a perception mock).
    void reset(robotik::SimulatedMission& p_mission) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::EpisodeClock const& p_clock,
                 std::span<float> p_observation) override;

private:

    robotik::VacuumGripper const* m_gripper = nullptr;
};

// ****************************************************************************
//! Cup displacement (in steps of 3 cm, clamped to the workspace) and
//! suction (on above zero), through inverse kinematics on the arm group.
// ****************************************************************************
class PickPlaceAction final: public robotik::ActionAdapter
{
public:

    [[nodiscard]] robotik::Space space() const override;
    //! Finds the arm and the cup, and makes the ready posture the home.
    void setup(robotik::SimulatedMission& p_mission) override;
    void apply(std::span<float const> p_action,
               robotik::SimulatedMission& p_mission) override;

private:

    robotik::JointGroup* m_arm = nullptr;
    robotik::VacuumGripper* m_gripper = nullptr;
};

// ****************************************************************************
//! Dense shaping: reach the cube top, carry it above the box, a bonus
//! at the first grasp; success when the cube rests in the box.
// ****************************************************************************
class PickPlaceReward final: public robotik::RewardEvaluator
{
public:

    void setup(robotik::SimulatedMission const& p_mission) override;
    void reset(robotik::SimulatedMission const& p_mission) override;
    [[nodiscard]] robotik::StepResult
    evaluate(robotik::SimulatedMission const& p_mission) override;

private:

    robotik::VacuumGripper const* m_gripper = nullptr;
    bool m_grasped = false;
};

//! The three parts, ready for a @ref robotik::SimulationEnvironment.
[[nodiscard]] robotik::SimulationEnvironment::Parts pickPlaceParts();

void convergedPolicy(std::span<float const> p_observation,
                     std::span<float> p_action);

//! @p_mix 0 = noise, 1 = converged recipe. In between: blend.
void pickPlacePolicy(std::span<float const> p_observation,
                     std::span<float> p_action,
                     float p_mix,
                     robotik::Random* p_noise);

//! Visible phase (approach / grasp / carry / drop).
[[nodiscard]] char const* policyPhase(std::span<float const> p_observation);
