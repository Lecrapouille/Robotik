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
//!   with the scenario, or after @c max_steps (a time limit).
//! - Expects: the simulation is opened (and watched, if its cameras need
//!   pictures) before @ref robotik::ScenarioEnvironment::open.
//! - Errors: a spec or a scenario that does not fit is a @ref
//!   robotik::Result from @ref robotik::ScenarioEnvironment::open.
//! - Not real time: a condition is evaluated by its text at each step (the
//!   simulation caches it); one step runs several physics steps.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Learning/Environment.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace robotik
{

class Robot;

// ****************************************************************************
//! One scenario file as a learning environment: the generic environment of
//! the C interface (@c rk_pool_open) and of PyRobotIK.
//!
//! Why: a learning program often only needs "move the joints, read the
//! joints, score with the conditions of the scenario". This class gives
//! that with no observation, action or reward class to write. When the
//! task needs more (a Cartesian action, sensors in the observation), write
//! the parts of a @ref robotik::SimulationEnvironment instead.
//!
//! When: give it to an @ref robotik::EnvironmentPool, one copy per
//! environment. The copies step on the threads of the pool: a copy whose
//! cameras are drawn defers them (@ref robotik::SceneFeed::setDeferred),
//! and the owner of the pool draws them after each step, on the thread of
//! the OpenGL context.
//!
//! Limits: the robot is commanded outside the skills. A scenario whose
//! controller runs a skill that reserves a joint of the robot is refused,
//! because that skill would refuse the actions: give a scenario without
//! controller (a @c .rl.yaml file).
//!
//! @code
//! // Opens the scenario, then makes the environment of its only robot,
//! // rewarded when the cube is in the box.
//! robotik::StandaloneSimulation opened =
//!     robotik::require(robotik::StandaloneSimulation::open(scenario));
//! robotik::ScenarioEnvironment::Spec spec;
//! spec.rewards = { "(inside red_cube box)" };
//! spec.weights = { 1.0 };
//! spec.max_steps = 200;
//! std::unique_ptr<robotik::ScenarioEnvironment> environment =
//!     robotik::require(robotik::ScenarioEnvironment::open(std::move(opened), spec));
//! std::vector<float> observation(environment->observationSize());
//! environment->reset(robotik::Seed(1), observation);
//! @endcode
// ****************************************************************************
class ScenarioEnvironment final: public Environment, private compages::NotCopiable
{
public:

    // *************************************************************************
    //! What the environment reads and rewards, the same for every copy of a
    //! pool.
    // *************************************************************************
    struct Spec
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
        //! Time between two actions: a multiple of @ref physics.
        Seconds control{ 0.05 };
        //! Time of one physics step.
        Seconds physics{ 0.01 };
        //! Actions before a time limit. 0: none.
        std::uint32_t max_steps = 0;
    };

    // -------------------------------------------------------------------------
    //! Makes the environment of an opened simulation.
    //! @param p_opened The simulation, opened and watched if it needs
    //!   pictures: the environment owns it.
    //! @param p_spec What the environment reads and rewards.
    //! @return The environment, or why the spec or the scenario does not fit:
    //!   periods that are not positive, a weight missing, a robot not found
    //!   (or several robots and none named), a controller whose skill
    //!   reserves a joint of the robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<ScenarioEnvironment>>
    open(StandaloneSimulation p_opened, Spec p_spec);

    ScenarioEnvironment(ScenarioEnvironment&&) = delete;
    ScenarioEnvironment& operator=(ScenarioEnvironment&&) = delete;

    [[nodiscard]] std::size_t observationSize() const override;
    [[nodiscard]] std::size_t actionSize() const override;
    void reset(Seed p_seed, std::span<float> p_observation) override;
    StepResult step(std::span<float const> p_action,
                    std::span<float> p_observation) override;

    //! The simulation of the environment: its world, its feed, its verdict.
    [[nodiscard]] StandaloneSimulation& getSimulation()
    {
        return m_opened;
    }

    //! The robot driven, as its skills see it.
    [[nodiscard]] Robot& getRobot()
    {
        return *m_robot;
    }

private:

    //! Use @ref open.
    ScenarioEnvironment(StandaloneSimulation p_opened, Spec p_spec, Robot& p_robot);
    //! Writes the joints and the observed conditions.
    void observe(std::span<float> p_observation);

    Spec m_spec;
    StandaloneSimulation m_opened;
    //! Found once at @ref open: the simulation owns it.
    Robot* m_robot;
    std::size_t m_joints = 0;
    std::uint32_t m_steps = 0;
    //! Physics steps per action.
    int m_substeps = 1;
};

} // namespace robotik
