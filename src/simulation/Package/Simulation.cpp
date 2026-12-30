// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/World/World.hpp"

#include <stdexcept>

namespace robotik
{

// ----------------------------------------------------------------------------
char const* toString(Simulation::Outcome p_outcome)
{
    switch (p_outcome)
    {
        case Simulation::Outcome::Running:
            return "running";
        case Simulation::Outcome::ControllerSucceeded:
            return "controller succeeded";
        case Simulation::Outcome::ControllerFailed:
            return "controller failed";
        case Simulation::Outcome::StopCondition:
            return "stop condition";
        case Simulation::Outcome::DialogDone:
            return "dialog done";
        case Simulation::Outcome::Timeout:
            return "timeout";
        case Simulation::Outcome::AssertionFailed:
            return "assertion failed";
        case Simulation::Outcome::Interrupted:
            return "interrupted";
    }
    return "?";
}

// ----------------------------------------------------------------------------
Simulation::Simulation(compages::world::World& p_world,
                       Scenario p_scenario,
                       ScenarioLogic* p_logic)
    : m_scenario(std::move(p_scenario)),
      m_mission(p_world, m_scenario.cell, m_scenario.mission, p_logic),
      m_assertions(m_scenario.assertions)
{
    // Read every condition now: a typo stops the load, not the run.
    std::string const where = m_scenario.file.string() + ": ";
    for (std::string const& text : m_assertions.conditions())
    {
        Result<Condition> condition =
            compileCondition(text, m_mission.vocabulary());
        if (!condition)
        {
            throw std::runtime_error(where + "assertion " + condition.error());
        }
        m_conditions.push_back(condition.take());
    }
    if (!m_scenario.stop_when.empty())
    {
        Result<Condition> condition =
            compileCondition(m_scenario.stop_when, m_mission.vocabulary());
        if (!condition)
        {
            throw std::runtime_error(where + "stop_when " + condition.error());
        }
        m_stop_when = condition.take();
    }
}

// ----------------------------------------------------------------------------
void Simulation::reset(Seed p_seed)
{
    m_mission.reset(p_seed);
    m_outcome = Outcome::Running;
    m_assertions = AssertionEngine(m_scenario.assertions);
    m_colors.clear();
}

// ----------------------------------------------------------------------------
void Simulation::step(Seconds p_dt)
{
    // A plugin that owns the clock calls step for each physics substep.
    // Only the outer call may dispatch the plugin update.
    if (!m_plugin || m_dispatching_plugin || !m_plugin->ownsClock())
    {
        m_mission.step(p_dt);
        if (!m_mission.suspended())
        {
            settle();
        }
    }
    if (m_plugin && !m_dispatching_plugin)
    {
        struct Reset
        {
            bool& flag;
            ~Reset() { flag = false; }
        };
        m_dispatching_plugin = true;
        Reset const reset{ m_dispatching_plugin };
        m_plugin->afterStep(p_dt);
    }
}

// ----------------------------------------------------------------------------
void Simulation::settle()
{
    if (finished())
    {
        return;
    }
    // One measure per step, shared by every condition. The table is kept
    // from step to step: its strings are not allocated again.
    m_mission.measure(m_metrics);
    Metrics const& metrics = m_metrics;
    m_assertions.update(
        time(),
        [this, &metrics](std::size_t p_condition)
        { return robotik::evaluate(m_conditions[p_condition], metrics); });
    announceChecks();

    Status const status = m_mission.status();
    if (status == Status::SUCCESS)
    {
        finish(Outcome::ControllerSucceeded);
    }
    else if (status == Status::FAILURE)
    {
        finish(Outcome::ControllerFailed);
    }
    else if (m_assertions.stopRequested())
    {
        finish(Outcome::AssertionFailed);
    }
    else if (!m_stop_when.nodes.empty() &&
             robotik::evaluate(m_stop_when, metrics).holds)
    {
        finish(Outcome::StopCondition);
    }
    else if (m_mission.isDialogDone())
    {
        finish(Outcome::DialogDone);
    }
    else if (m_scenario.timeout.value() > 0.0 && time() >= m_scenario.timeout)
    {
        finish(Outcome::Timeout);
    }
}

// ----------------------------------------------------------------------------
void Simulation::finish(Outcome p_outcome)
{
    m_outcome = p_outcome;
    m_mission.stopController();
    Metrics const metrics = m_mission.metrics();
    m_assertions.conclude(
        time(),
        [this, &metrics](std::size_t p_condition)
        { return robotik::evaluate(m_conditions[p_condition], metrics); });
    announceChecks();
    ended(p_outcome);
}

// ----------------------------------------------------------------------------
void Simulation::announceChecks()
{
    std::vector<Check> const& checks = m_assertions.checks();
    if (m_colors.size() != checks.size())
    {
        m_colors.assign(checks.size(), 2U);
    }
    for (std::size_t i = 0; i < checks.size(); ++i)
    {
        std::uint8_t const green = ok(checks[i]) ? 1U : 0U;
        if (m_colors[i] != green)
        {
            m_colors[i] = green;
            assertionChanged(i, green == 1U);
        }
    }
}

// ----------------------------------------------------------------------------
void Simulation::conclude()
{
    if (!finished())
    {
        finish(Outcome::Interrupted);
    }
}

// -----------------------------------------------------------------------------
Evaluation Simulation::evaluate(std::string_view p_condition) const
{
    Result<Condition> condition =
        compileCondition(p_condition, m_mission.vocabulary());
    if (!condition)
    {
        Evaluation failed;
        failed.detail = condition.error();
        return failed;
    }
    return robotik::evaluate(condition.value(), m_mission.metrics());
}

} // namespace robotik
