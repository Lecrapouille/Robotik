// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 23-LearningEnvironment.cpp
//! Turn a simulation into an environment for reinforcement learning.
//!
//! In reinforcement learning, a program (the policy) learns by trial and error.
//! It reads an observation, chooses an action and receives a reward. An attempt
//! is an episode. RobotIK gives the environment. It does not train: use a
//! library for this, from Python with PyRobotIK for example.
//!
//! The policy here is one line of C++. It shows that the task can be done.
// ****************************************************************************

#include "RobotIK/Common/Random.hpp"
#include "RobotIK/Simulation/Learning/SimulationEnvironment.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <span>
#include <utility>

using namespace robotik::literals;

//! The task: put joint2 at this angle.
static constexpr float GOAL = 0.8F;

// -----------------------------------------------------------------------------
//! Finds the joint of the task. Each part calls it once, in its `setup`. Training
//! makes millions of steps: a search by name in each of them costs time.
static robotik::Revolute findShoulder(robotik::Simulation const& p_simulation)
{
    return p_simulation.cell().robot().joints().requireRevolute("joint2");
}

// -----------------------------------------------------------------------------
//! @return The measured angle of a joint, in rad.
static float angleOf(robotik::Simulation const& p_simulation,
                     robotik::Revolute p_joint)
{
    return static_cast<float>(
        p_simulation.cell().robot().joints().position(p_joint).value());
}

// ****************************************************************************
//! What the policy sees: the distance to the goal. Do not give it a value that
//! the real robot cannot measure.
// ****************************************************************************
class Observation final: public robotik::ObservationBuilder
{
public:

    // -----------------------------------------------------------------------------
    //! The name, the limits and the unit of each value.
    robotik::Space space() const override
    {
        return robotik::Space().add("error", -3.2F, 3.2F, "rad");
    }

    // -----------------------------------------------------------------------------
    //! Called once, when the simulation is ready.
    void setup(robotik::Simulation& p_simulation) override
    {
        m_shoulder = findShoulder(p_simulation);
    }

    // -----------------------------------------------------------------------------
    //! Writes the values in the memory of the caller.
    void observe(robotik::Simulation const& p_simulation,
                 robotik::EpisodeClock const&,
                 std::span<float> p_observation) override
    {
        p_observation[0] = GOAL - angleOf(p_simulation, m_shoulder);
    }

private:

    robotik::Revolute m_shoulder; //!< Joint of the task.
};

// ****************************************************************************
//! What the policy does: move the target of joint2 a little.
// ****************************************************************************
class Action final: public robotik::ActionAdapter
{
public:

    // -----------------------------------------------------------------------------
    //! At most 0.1 rad per action.
    robotik::Space space() const override
    {
        return robotik::Space().add("step", -0.1F, 0.1F, "rad");
    }

    // -----------------------------------------------------------------------------
    //! Called once, when the simulation is ready.
    void setup(robotik::Simulation& p_simulation) override
    {
        m_shoulder = findShoulder(p_simulation);
    }

    // -----------------------------------------------------------------------------
    //! Commands the joint. The environment makes the time pass.
    void apply(std::span<float const> p_action,
               robotik::Simulation& p_simulation) override
    {
        float const step = std::clamp(p_action[0], -0.1F, 0.1F);
        robotik::Axis(p_simulation.cell().robot().joints(), m_shoulder)
            .moveTo(robotik::Radians(angleOf(p_simulation, m_shoulder) + step));
    }

private:

    robotik::Revolute m_shoulder; //!< Joint of the task.
};

// ****************************************************************************
//! How a step is scored: a penalty that is small near the goal.
// ****************************************************************************
class Reward final: public robotik::RewardEvaluator
{
public:

    // -----------------------------------------------------------------------------
    //! Called once, when the simulation is ready.
    void setup(robotik::Simulation const& p_simulation) override
    {
        m_shoulder = findShoulder(p_simulation);
    }

    // -----------------------------------------------------------------------------
    //! The episode ends with a success at 0.02 rad from the goal.
    robotik::StepResult
    evaluate(robotik::Simulation const& p_simulation) override
    {
        float const error = std::abs(GOAL - angleOf(p_simulation, m_shoulder));
        if (error <= 0.02F)
        {
            return { 1.0F, robotik::EpisodeEnd::Success };
        }
        return { -error, robotik::EpisodeEnd::None };
    }

private:

    robotik::Revolute m_shoulder; //!< Joint of the task.
};

// ****************************************************************************
//! Result of an episode.
// ****************************************************************************
struct Score
{
    float total = 0.0F; //!< Sum of the rewards.
    robotik::EpisodeEnd end = robotik::EpisodeEnd::None; //!< Why it ended.
};

// -----------------------------------------------------------------------------
//! Plays one episode.
//! @param p_random If null, the good policy; else random actions.
static Score play(robotik::Environment& p_environment,
                  robotik::Random* p_random)
{
    std::array<float, 1> observation{};
    std::array<float, 1> action{};
    Score score;
    // The seed fixes all the random values of the simulation: with the same
    // seed and the same actions, the episode is the same.
    p_environment.reset(robotik::Seed{ 1U }, observation);
    while (score.end == robotik::EpisodeEnd::None)
    {
        // The policy. The good one goes to the goal. A trained one is a neural
        // network at this place.
        action[0] = p_random == nullptr
                        ? observation[0]
                        : static_cast<float>(p_random->uniform(-0.1, 0.1));
        robotik::StepResult const result =
            p_environment.step(action, observation);
        score.total += result.reward;
        score.end = result.end;
    }
    return score;
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: give the three parts.
    robotik::SimulationEnvironment::Parts parts;
    parts.observation = std::make_unique<Observation>();
    parts.action = std::make_unique<Action>();
    parts.reward = std::make_unique<Reward>();

    // Step 2: the time. An action stays active for 0.1 s, that is 10 steps
    // of the physics. An episode has 50 actions at most.
    robotik::EnvironmentTiming const timing{ .physics_step = 0.01_s,
                                             .control_period = 0.1_s,
                                             .max_steps = 50U };

    // Step 3: make the environment on a simulation. To learn quickly,
    // EnvironmentPool runs many copies in parallel.
    std::unique_ptr<robotik::SimulationEnvironment> environment =
        robotik::require(robotik::SimulationEnvironment::open(
            robotik::require(robotik::Simulation::openRobot(
                "robotik.robots.generic.arm6.arm_6axis")),
            std::move(parts),
            timing));

    // Step 4: play the good policy two times, then random actions.
    robotik::Random random(robotik::Seed{ 7U });
    Score const good = play(*environment, nullptr);
    Score const again = play(*environment, nullptr);
    Score const lost = play(*environment, &random);
    std::cout << "Good policy: " << good.total << " ("
              << robotik::toString(good.end) << "), again: " << again.total
              << ", random actions: " << lost.total << " ("
              << robotik::toString(lost.end) << ")\n";

    // Step 5: check. The good policy succeeds, two times with the same score,
    // and it is better than random actions.
    bool const success = good.end == robotik::EpisodeEnd::Success;
    bool const repeatable = std::abs(good.total - again.total) < 1e-4F;
    return success && repeatable && good.total > lost.total ? EXIT_SUCCESS
                                                            : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
