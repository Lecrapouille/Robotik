// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ScenarioEnvironment.hpp
//! Turns a scenario file into a learning environment without writing C++:
//! the agent moves every joint of one robot, sees the joints and the value
//! of some conditions, and is rewarded by other conditions.
//!
//! @par Contract
//! - Promises: the action is the target position of each joint of the robot
//!   (in its order); the observation is the positions, then the speeds of
//!   the joints, then the value of each observed condition (0 while it is
//!   unknown); the reward is the weighted sum of the reward conditions,
//!   plus @c success or @c failure when the scenario ends. The episode ends
//!   with the scenario, or after @c max_steps (a time limit). A technical error
//!   aborts the episode, as in every @ref robotik::SimulationEnvironment.
//! - Expects: the simulation is opened (and watched, if its cameras need
//!   pictures) before @ref robotik::openScenarioEnvironment.
//! - Errors: a spec or a scenario that does not fit, a condition with a typo
//!   included, is a @ref robotik::Result.
//! - Not real time: the metrics of the scenario are measured once per step; one
//!   step runs several physics steps.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Learning/SimulationEnvironment.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace robotik
{

class Simulation;

// ****************************************************************************
//! What a learning environment made from a scenario file reads and rewards, the
//! same for every copy of a pool (@ref openScenarioEnvironment).
// ****************************************************************************
struct ScenarioTask
{
    //! The robot driven. Empty: the only robot of the scenario.
    std::string robot{};
    //! Conditions observed after the joints, such as
    //! @c "(distance tool0 red_cube)".
    std::vector<std::string> observations{};
    //! Conditions summed into the reward, each with its weight.
    std::vector<std::string> rewards{};
    //! One weight per reward condition.
    std::vector<double> weights{};
    //! Added to the reward of the step where the scenario passes.
    double success = 0.0;
    //! Added to the reward of the step where the scenario fails.
    double failure = 0.0;
    //! Time between two actions, time of a physics step, actions before a time
    //! limit (0 here: none).
    EnvironmentTiming timing{ .physics_step = Seconds(0.01),
                              .control_period = Seconds(0.05),
                              .max_steps = 0U };
};

// ----------------------------------------------------------------------------
//! Makes the learning environment of a scenario file: the generic one of the C
//! interface (@c rk_pool_open) and of PyRobotIK.
//!
//! Why: a learning program often only needs "move the joints, read the
//! joints, score with the conditions of the scenario". This gives that with no
//! observation, action or reward class to write: it brings three ready parts
//! to a @ref SimulationEnvironment. When the task needs more (a Cartesian
//! action, sensors in the observation), write the parts instead.
//!
//! When: give it to an @ref EnvironmentPool, one copy per environment. The
//! copies step on the threads of the pool: a copy whose cameras are drawn
//! defers them (@ref SceneFeed::setDeferred), and the owner of the pool draws
//! them after each step, on the thread of the OpenGL context.
//!
//! Limits: the robot is commanded outside the skills. A scenario whose
//! controller runs a skill that reserves a joint of the robot is refused,
//! because that skill would refuse the actions: give a scenario without
//! controller (a @c .rl.yaml file).
//!
//! @code
//! // Opens the scenario, then makes the environment of its only robot,
//! // rewarded when the cube is in the box.
//! auto opened =
//!     robotik::require(robotik::Simulation::open(scenario));
//! robotik::ScenarioTask task;
//! task.rewards = { "(inside red_cube box)" };
//! task.weights = { 1.0 };
//! task.timing.max_steps = 200;
//! auto environment = robotik::require(
//!     robotik::openScenarioEnvironment(std::move(opened), task));
//! std::vector<float> observation(environment->observationSize());
//! environment->reset(robotik::Seed(1), observation);
//! @endcode
//!
//! @param p_opened The simulation, opened and watched if it needs
//!   pictures: the environment owns it.
//! @param p_task What the environment reads and rewards.
//! @return The environment, or why the task or the scenario does not fit:
//!   periods that are not positive, a weight missing, a condition that does not
//!   compile, a robot not found (or several robots and none named), a
//!   controller whose skill reserves a joint of the robot.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::unique_ptr<SimulationEnvironment>>
openScenarioEnvironment(std::unique_ptr<Simulation> p_opened,
                        ScenarioTask const& p_task);

} // namespace robotik
