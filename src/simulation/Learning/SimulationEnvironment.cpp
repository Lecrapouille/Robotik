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

namespace robotik
{

// -----------------------------------------------------------------------------
SimulationEnvironment::SimulationEnvironment(Scenario p_scenario,
                                             Parts p_parts,
                                             EnvironmentTiming p_timing)
    : m_parts(std::move(p_parts)), m_timing(p_timing)
{
    if (m_parts.observation == nullptr || m_parts.action == nullptr ||
        m_parts.reward == nullptr)
    {
        throw std::invalid_argument(
            "An environment needs an observation, an action and a reward");
    }
    double const ratio =
        m_timing.control_period.value() / m_timing.physics_step.value();
    if (!(m_timing.physics_step.value() > 0.0) || ratio < 1.0 - 1e-9 ||
        std::abs(ratio - std::round(ratio)) > 1e-9)
    {
        throw std::invalid_argument(
            "The control period must be a whole number of physics steps");
    }
    m_substeps = static_cast<std::uint32_t>(std::lround(ratio));
    m_clock.max_steps = m_timing.max_steps;
    m_observation_space = m_parts.observation->space();
    m_action_space = m_parts.action->space();

    // A description that cannot be built is a mistake of the program that
    // makes the environment: it throws, with the message of the Result.
    // Keep the world, story, faults and plugin parameters. The agent
    // drives the robots and the reward decides when the episode ends.
    p_scenario.mission.controller = {};
    p_scenario.mission.role = {};
    p_scenario.timeout = {};
    p_scenario.stop_when.clear();
    p_scenario.assertions.clear();
    m_simulation = robotik::require(
        Simulation::open(std::move(p_scenario), m_parts.logic.get()));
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
        for (std::uint32_t i = 0; i < m_substeps; ++i)
        {
            m_simulation->step(m_timing.physics_step);
        }
        ++m_clock.steps;
        result = m_parts.reward->evaluate(*m_simulation);
        if (!done(result) && m_clock.steps >= m_timing.max_steps)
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
