// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulationEnvironment.hpp
//! Builds a learning task from three parts: the information the agent receives,
//! the commands it sends, and the score it earns. Each part can be replaced
//! separately.
//!
//! @li @ref robotik::ObservationBuilder — what the agent may know, as a @ref
//!     robotik::Space;
//! @li @ref robotik::ActionAdapter — how a float vector becomes robot commands;
//! @li @ref robotik::RewardEvaluator — how a step is scored, and when the task
//!     ends.
//!
//! The environment owns its simulation. A seed sets the initial world. Each
//! command stays active for a fixed duration. Reaching the step limit ends the
//! episode as truncated; a technical error aborts it. The same environment runs
//! without a window in a pool, a test or a Python interface.
//!
//! @code
//! robotik::SimulationEnvironment::Parts parts;
//! parts.observation = std::make_unique<MyObservation>();
//! parts.action = std::make_unique<MyAction>();
//! parts.reward = std::make_unique<MyReward>();
//! robotik::Scenario scenario = robotik::require(robotik::loadScenario(path, assets));
//! auto env = robotik::require(robotik::SimulationEnvironment::open(
//!     std::move(scenario),
//!     std::move(parts),
//!     { .control_period = Seconds(0.1), .max_steps = 100 }));
//! @endcode
//!
//! @par Contract
//! - Promises: an episode starts from the seed given to @c reset; a technical
//!   error aborts the episode instead of the program. The one cycle of every
//!   learning environment on a simulation: apply the action, hold it for a
//!   control period, score, observe.
//! - Expects: the three parts are given.
//! - Errors: a missing part, a control period that is not a positive multiple
//!   of the physics step, or a scenario that cannot be built, is a
//!   @ref robotik::Result of @c open.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Learning/Environment.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/Scenario.hpp"
#include "RobotIK/Simulation/Scene/SceneFeed.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Progress of the running episode, as the parts see it.
//!
//! @code
//! float const time_left = 1.0f - float(p_clock.steps) /
//! float(p_clock.max_steps);
//! @endcode
// ****************************************************************************
struct EpisodeClock
{
    //! Steps done in the episode.
    std::uint32_t steps = 0;
    //! Step budget of the episode; 0 without a limit.
    std::uint32_t max_steps = 0;
};

// ****************************************************************************
//! Writes what the agent may know. Prefer sensors and beliefs; mark the
//! dimensions read from the ground truth as privileged in @ref space.
//!
//! @code
//! class JointsObservation final : public robotik::ObservationBuilder
//! {
//! public:
//!     robotik::Space space() const override
//!     {
//!         return robotik::Space().add("q0", -3.2f, 3.2f, "rad").add("q1",
//!         -3.2f, 3.2f, "rad");
//!     }
//!     void observe(robotik::Simulation const& p_simulation, robotik::EpisodeClock
//!     const&,
//!                  std::span<float> p_obs) override
//!     {
//!         auto const q = p_simulation.robot().joints().positions();
//!         p_obs[0] = float(q[0]);
//!         p_obs[1] = float(q[1]);
//!     }
//! };
//! @endcode
// ****************************************************************************
class ObservationBuilder
{
public:

    virtual ~ObservationBuilder() = default;

    //! @return Layout of the observation.
    [[nodiscard]] virtual Space space() const = 0;

    //! Called once, after the simulation is built.
    virtual void setup(Simulation& /*p_simulation*/)
    {
        // Nothing to do by default.
    }

    //! Called at each episode start, after the world is reset.
    virtual void reset(Simulation& /*p_simulation*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Writes the observation of the current state.
    //! @param p_simulation The running simulation.
    //! @param p_clock Progress of the episode.
    //! @param p_observation Buffer of @c space().size() floats to fill.
    // -------------------------------------------------------------------------
    virtual void observe(Simulation const& p_simulation,
                         EpisodeClock const& p_clock,
                         std::span<float> p_observation) = 0;
};

// ****************************************************************************
//! Turns an action vector into robot commands. It does not advance time:
//! the environment holds the commands for the control period.
//!
//! @code
//! class JointTargets final : public robotik::ActionAdapter
//! {
//! public:
//!     robotik::Space space() const override
//!     {
//!         return robotik::Space::unnamed("q", 2);
//!     }
//!     void apply(std::span<float const> p_action,
//!                robotik::Simulation& p_simulation) override
//!     {
//!         auto& joints = p_simulation.robot().joints();
//!         joints.moveTo(0, p_action[0]);
//!         joints.moveTo(1, p_action[1]);
//!     }
//! };
//! @endcode
// ****************************************************************************
class ActionAdapter
{
public:

    virtual ~ActionAdapter() = default;

    //! @return Layout of the action.
    [[nodiscard]] virtual Space space() const = 0;

    //! Called once, after the simulation is built (e.g. a ready posture).
    virtual void setup(Simulation& /*p_simulation*/)
    {
        // Nothing to do by default.
    }

    //! Called at each episode start, after the world is reset.
    virtual void reset(Simulation& /*p_simulation*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Writes the robot commands of an action.
    //! @param p_action @c space().size() floats.
    //! @param p_simulation The running simulation.
    // -------------------------------------------------------------------------
    virtual void apply(std::span<float const> p_action,
                       Simulation& p_simulation) = 0;
};

// ****************************************************************************
//! Scores a step from the simulation alone (never from the display).
//! @ref evaluate returns the reward and, when the task is over,
//! @ref EpisodeEnd::Success or @ref EpisodeEnd::Failure.
//!
//! The reward may read the ground truth (@c SimulatedCell::requirePose): it is not
//! part of what the agent sees.
//!
//! @code
//! robotik::StepResult Reach::evaluate(robotik::Simulation const& p_simulation)
//! {
//!     double const d = distanceToTarget(p_simulation);
//!     if (d < 0.01)
//!         return { 1.0f, robotik::EpisodeEnd::Success };
//!     return { float(-d), robotik::EpisodeEnd::None };
//! }
//! @endcode
// ****************************************************************************
class RewardEvaluator
{
public:

    virtual ~RewardEvaluator() = default;

    //! Called once, after the simulation is built.
    virtual void setup(Simulation const& /*p_simulation*/)
    {
        // Nothing to do by default.
    }
    //! Called at each episode start, after the world is reset.
    virtual void reset(Simulation const& /*p_simulation*/)
    {
        // Nothing to do by default.
    }

    // -------------------------------------------------------------------------
    //! Scores the step that just ended.
    //! @param p_simulation The running simulation.
    //! @return The reward, and the end of the task if it is over.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual StepResult
    evaluate(Simulation const& p_simulation) = 0;
};

// ****************************************************************************
//! How time flows in an episode.
//!
//! An agent does not act at each physics step: it holds an action for a
//! control period, as a real controller does. The control period is a whole
//! number of physics steps, and an episode is cut after @ref max_steps
//! actions.
// ****************************************************************************
struct EnvironmentTiming
{
    //! Step of the simulation.
    Seconds physics_step{ 0.01 };
    //! Duration an action is held: a whole number of physics steps.
    Seconds control_period{ 0.1 };
    //! Steps before the episode is truncated (@ref EpisodeEnd::TimeLimit);
    //! 0 for no limit.
    std::uint32_t max_steps = 100;
};

// ****************************************************************************
//! @ref Environment running a @ref SimulatedCell (example in the file
//! comment).
//!
//! Two ways to make one. From a @ref Scenario: the cell keeps its world, faults
//! and perception policy, its behavior tree and its assertions are dropped; the
//! agent drives, and the reward judges the episode. From a @ref Simulation
//! already opened (by a plugin, or watched by a view): nothing is dropped, the
//! episode also stops when the scenario ends (@ref openScenarioEnvironment).
// ****************************************************************************
class SimulationEnvironment final: public Environment
{
public:

    // -------------------------------------------------------------------------
    //! The swappable parts of the environment.
    // -------------------------------------------------------------------------
    struct Parts
    {
        //! What the agent sees (required).
        std::unique_ptr<ObservationBuilder> observation;
        //! How the agent acts (required).
        std::unique_ptr<ActionAdapter> action;
        //! How a step is scored (required).
        std::unique_ptr<RewardEvaluator> reward;
        //! Optional: perception, metrics, dressing of the cell.
        std::unique_ptr<ScenarioLogic> logic;
    };

    // -------------------------------------------------------------------------
    //! Builds the simulation of a scenario, without its controller nor its
    //! verdicts, then calls the @c setup of the parts.
    //! @param p_scenario World, events, faults and perception settings. The
    //!   agent and reward replace the controller and scenario checks.
    //! @param p_parts Observation, action, reward and optional scenario logic.
    //! @param p_timing Physics step, control period and step budget.
    //! @return The environment, or why a part is missing, the control period is
    //!   not a positive multiple of the physics step, or the world is wrong.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<SimulationEnvironment>>
    open(Scenario p_scenario, Parts p_parts, EnvironmentTiming p_timing);

    // -------------------------------------------------------------------------
    //! Same on a simulation already opened, kept as it is: its controller runs,
    //! and its end stops the steps of the action in progress. The reward says
    //! what that end means.
    //! @param p_simulation Now owned. A @c Parts::logic is refused: the
    //!   simulation already has its own.
    //! @param p_parts Observation, action and reward.
    //! @param p_timing Physics step, control period and step budget.
    //! @return The environment, or why it cannot be made.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<std::unique_ptr<SimulationEnvironment>>
    open(std::unique_ptr<Simulation> p_simulation,
         Parts p_parts,
         EnvironmentTiming p_timing);

    ~SimulationEnvironment() override;
    SimulationEnvironment(SimulationEnvironment&&) = delete;
    SimulationEnvironment& operator=(SimulationEnvironment&&) = delete;

    //! @return Floats of an observation.
    [[nodiscard]] std::size_t observationSize() const override
    {
        return m_observation_space.size();
    }

    //! @return Floats of an action.
    [[nodiscard]] std::size_t actionSize() const override
    {
        return m_action_space.size();
    }

    //! @return Layout of the observation, from the observation part.
    [[nodiscard]] Space observationSpace() const override
    {
        return m_observation_space;
    }

    //! @return Layout of the action, from the action part.
    [[nodiscard]] Space actionSpace() const override
    {
        return m_action_space;
    }

    //! @return How time flows in an episode.
    [[nodiscard]] EnvironmentTiming const& timing() const
    {
        return m_timing;
    }

    //! Resets the world with @p_seed, then the parts; writes the first
    //! observation.
    void reset(Seed p_seed, std::span<float> p_observation) override;

    //! Applies the action, runs the physics for one control period, scores
    //! the step; truncates at the budget, aborts on a technical error.
    StepResult step(std::span<float const> p_action,
                    std::span<float> p_observation) override;

    //! @return The simulation, e.g. to render one environment of a pool.
    [[nodiscard]] Simulation& simulation()
    {
        return *m_simulation;
    }

    //! @return Why the last episode was aborted, empty otherwise.
    [[nodiscard]] std::string const& abortReason() const
    {
        return m_abort;
    }

private:

    //! See @ref open: everything is checked.
    SimulationEnvironment(std::unique_ptr<Simulation> p_simulation,
                          Parts p_parts,
                          EnvironmentTiming p_timing,
                          std::uint32_t p_substeps);

    //! Observation, action, reward and scenario logic.
    Parts m_parts;
    //! Physics step, control period and step budget.
    EnvironmentTiming m_timing;
    //! Physics steps per control period.
    std::uint32_t m_substeps = 1;
    //! Layout of the observation.
    Space m_observation_space;
    //! Layout of the action.
    Space m_action_space;
    //! Progress of the running episode.
    EpisodeClock m_clock;
    //! Why the last episode was aborted.
    std::string m_abort;
    //! The cell and its world. Declared last: destroyed before the scenario
    //! logic it uses.
    std::unique_ptr<Simulation> m_simulation;
};

} // namespace robotik
