// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Learning/SimulationEnvironment.hpp"

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! What every environment checks before a world is built.
//! @return The physics steps in one control period.
static Result<std::uint32_t> check(SimulationEnvironment::Parts const& p_parts,
                                   EnvironmentTiming const& p_timing)
{
    if (p_parts.observation == nullptr || p_parts.action == nullptr ||
        p_parts.reward == nullptr)
    {
        return failure(
            "an environment needs an observation, an action and a reward");
    }
    if (!(p_timing.control_period.value() > 0.0) ||
        !(p_timing.physics_step.value() > 0.0))
    {
        return failure("the control and physics periods must be positive");
    }
    double const ratio =
        p_timing.control_period.value() / p_timing.physics_step.value();
    if (!std::isfinite(ratio) || std::round(ratio) < 1.0 ||
        std::abs(ratio - std::round(ratio)) > 1e-9 * ratio)
    {
        return failure(
            "the control period must be a whole number of physics steps");
    }
    return static_cast<std::uint32_t>(std::lround(ratio));
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<SimulationEnvironment>>
SimulationEnvironment::open(Scenario p_scenario,
                            Parts p_parts,
                            EnvironmentTiming p_timing)
{
    ROBOTIK_TRY_LET(substeps, check(p_parts, p_timing));
    // Keep the world, story, faults and plugin parameters. The agent
    // drives the robots and the reward decides when the episode ends.
    p_scenario.mission.controller = {};
    p_scenario.mission.role = {};
    p_scenario.timeout = {};
    p_scenario.stop_when.clear();
    p_scenario.assertions.clear();
    ROBOTIK_TRY_LET(
        simulation,
        Simulation::open(std::move(p_scenario), p_parts.logic.get()));
    return std::unique_ptr<SimulationEnvironment>(new SimulationEnvironment(
        std::move(simulation), std::move(p_parts), p_timing, substeps));
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<SimulationEnvironment>>
SimulationEnvironment::open(std::unique_ptr<Simulation> p_simulation,
                            Parts p_parts,
                            EnvironmentTiming p_timing)
{
    ROBOTIK_TRY_LET(substeps, check(p_parts, p_timing));
    if (p_simulation == nullptr)
    {
        return failure("the environment needs a simulation");
    }
    if (p_parts.logic != nullptr)
    {
        return failure("the simulation is already open: give its logic to "
                       "Simulation::open");
    }
    return std::unique_ptr<SimulationEnvironment>(new SimulationEnvironment(
        std::move(p_simulation), std::move(p_parts), p_timing, substeps));
}

// -----------------------------------------------------------------------------
SimulationEnvironment::SimulationEnvironment(
    std::unique_ptr<Simulation> p_simulation,
    Parts p_parts,
    EnvironmentTiming p_timing,
    std::uint32_t p_substeps)
    : m_parts(std::move(p_parts)),
      m_timing(p_timing),
      m_substeps(p_substeps),
      m_observation_space(m_parts.observation->space()),
      m_action_space(m_parts.action->space()),
      m_simulation(std::move(p_simulation))
{
    m_clock.max_steps = m_timing.max_steps;
    m_parts.observation->setup(*m_simulation);
    m_parts.action->setup(*m_simulation);
    m_parts.reward->setup(*m_simulation);
}

SimulationEnvironment::~SimulationEnvironment() = default;

// -----------------------------------------------------------------------------
void SimulationEnvironment::reset(Seed p_seed, std::span<float> p_observation)
{
    m_abort.clear();
    m_clock.steps = 0;
    m_simulation->reset(p_seed);
    m_parts.action->reset(*m_simulation);
    m_parts.reward->reset(*m_simulation);
    m_parts.observation->reset(*m_simulation);
    m_parts.observation->observe(*m_simulation, m_clock, p_observation);
}

// -----------------------------------------------------------------------------
StepResult SimulationEnvironment::step(std::span<float const> p_action,
                                       std::span<float> p_observation)
{
    StepResult result;
    try
    {
        m_parts.action->apply(p_action, *m_simulation);
        // The scenario may end in the middle of the period: what follows would
        // be measured on a world that nobody drives any more.
        for (std::uint32_t i = 0; i < m_substeps && !m_simulation->finished();
             ++i)
        {
            m_simulation->step(m_timing.physics_step);
        }
        if (!m_simulation->error().empty())
        {
            throw std::runtime_error(m_simulation->error());
        }
        ++m_clock.steps;
        result = m_parts.reward->evaluate(*m_simulation);
        if (!done(result) && m_timing.max_steps > 0U &&
            m_clock.steps >= m_timing.max_steps)
        {
            result.end = EpisodeEnd::TimeLimit;
        }
        m_parts.observation->observe(*m_simulation, m_clock, p_observation);
    }
    catch (std::exception const& error)
    {
        // A solver or a part gave up: the episode says nothing about the
        // policy. The pool restarts it like any other ended episode.
        m_abort = error.what();
        result.reward = 0.0F;
        result.end = EpisodeEnd::Aborted;
        std::ranges::fill(p_observation, 0.0F);
    }
    return result;
}

} // namespace robotik
