// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Learning/SimulationEnvironment.hpp"

#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The agent drives and the reward judges: the behavior tree of the cell does
//! not run.
static SimulatedMissionSpec forLearning(SimulatedMissionSpec p_spec)
{
    p_spec.controller.behavior_tree.clear();
    return p_spec;
}

// -----------------------------------------------------------------------------
SimulationEnvironment::SimulationEnvironment(CellDesc p_desc,
                                             SimulatedMissionSpec p_spec,
                                             Parts p_parts,
                                             EnvironmentTiming p_timing,
                                             ViewMaker const& p_view)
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
    m_cell.emplace(robotik::require(
        StandaloneMission::open(std::move(p_desc),
                             forLearning(std::move(p_spec)),
                             m_parts.logic.get(),
                             p_view)));
    m_parts.observation->setup(m_cell->mission());
    m_parts.action->setup(m_cell->mission());
    m_parts.reward->setup(m_cell->mission());
}

SimulationEnvironment::~SimulationEnvironment() = default;

// -----------------------------------------------------------------------------
void SimulationEnvironment::reset(Seed p_seed, std::span<float> p_observation)
{
    m_abort.clear();
    m_clock.steps = 0;
    m_cell->mission().reset(p_seed);
    m_parts.action->reset(m_cell->mission());
    m_parts.reward->reset(m_cell->mission());
    m_parts.observation->reset(m_cell->mission());
    m_parts.observation->observe(m_cell->mission(), m_clock, p_observation);
}

// -----------------------------------------------------------------------------
StepResult SimulationEnvironment::step(std::span<float const> p_action,
                                       std::span<float> p_observation)
{
    StepResult result;
    try
    {
        m_parts.action->apply(p_action, m_cell->mission());
        for (std::uint32_t i = 0; i < m_substeps; ++i)
        {
            m_cell->mission().step(m_timing.physics_step);
        }
        ++m_clock.steps;
        result = m_parts.reward->evaluate(m_cell->mission());
        if (!done(result) && m_clock.steps >= m_timing.max_steps)
        {
            result.end = EpisodeEnd::TimeLimit;
        }
        m_parts.observation->observe(m_cell->mission(), m_clock, p_observation);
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
