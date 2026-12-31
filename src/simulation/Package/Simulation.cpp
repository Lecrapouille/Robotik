// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "PerceptionMock.hpp"
#include "StoryTalk.hpp"

#include "Compages/World/World.hpp"

#include <cmath>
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
        case Simulation::Outcome::PluginFailed:
            return "plugin failed";
    }
    return "?";
}

// -----------------------------------------------------------------------------
//! Reject invalid scenarios before creating drivers or starting a plugin.
static Scenario checked(Scenario p_scenario)
{
    robotik::require(validate(p_scenario));
    return p_scenario;
}

// -----------------------------------------------------------------------------
//! What the planner and the dialog may name: every entity of the world,
//! with its kind and its words.
static std::vector<PlanningEntity> namedEntities(CellDesc const& p_desc)
{
    std::vector<PlanningEntity> entities;
    for (EntityDesc const& entity : p_desc.entities)
    {
        PlanningEntity& named = entities.emplace_back();
        named.id = entity.id;
        named.kind = entity.kind;
        named.words = entity.words;
        named.color = entity.color;
        if (entity.shape)
        {
            named.size = Vector3m(Length(entity.shape->size.x),
                                  Length(entity.shape->size.y),
                                  Length(entity.shape->size.z));
        }
    }
    return entities;
}

// -----------------------------------------------------------------------------
Simulation::Simulation(compages::world::World& p_world,
                       Scenario p_scenario,
                       ScenarioLogic* p_logic)
    : m_scenario(checked(std::move(p_scenario))),
      m_cell(p_world, m_scenario.cell),
      m_mission(m_cell,
                m_scenario.mission,
                namedEntities(m_scenario.cell),
                m_scenario.cell.id),
      m_perception(std::make_unique<PerceptionMock>(m_cell, m_mission)),
      m_talk(std::make_unique<StoryTalk>(m_cell, m_mission)),
      m_logic(p_logic),
      m_faults(m_scenario.faults, m_scenario.random_faults),
      m_assertions(m_scenario.assertions)
{
    configure();
    // Read every condition now: a typo stops the load, not the run.
    std::string const where = m_scenario.file.string() + ": ";
    for (std::string const& text : m_assertions.conditions())
    {
        Result<Condition> condition = compileCondition(text, vocabulary());
        if (!condition)
        {
            throw std::runtime_error(where + "assertion " + condition.error());
        }
        m_conditions.push_back(condition.take());
    }
    if (!m_scenario.stop_when.empty())
    {
        Result<Condition> condition =
            compileCondition(m_scenario.stop_when, vocabulary());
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
    resetWorld(p_seed);
    m_outcome = Outcome::Running;
    m_assertions = AssertionEngine(m_scenario.assertions);
    m_colors.clear();
    m_error.clear();
}

// ----------------------------------------------------------------------------
Result<void> Simulation::plug(PluginSession& p_session)
{
    p_session.attach(*this);
    if (Result<void> started = p_session.start(); !started)
    {
        p_session.detach();
        return started;
    }
    m_plugin = &p_session;
    return success();
}

// ----------------------------------------------------------------------------
void Simulation::step(Seconds p_dt)
{
    // The plugin that owns the clock makes the periods itself, from its update
    // below: those calls come back here and move the cell alone.
    if (m_plugin == nullptr || m_in_plugin || !m_plugin->ownsClock())
    {
        advance(p_dt);
    }
    if (m_plugin == nullptr || m_in_plugin ||
        m_outcome == Outcome::PluginFailed)
    {
        return;
    }
    // Back to false on an exception of the plugin too.
    struct InPlugin
    {
        // -----------------------------------------------------------------------------
        explicit InPlugin(bool& p_flag) : flag(p_flag)
        {
            flag = true;
        }
        // -----------------------------------------------------------------------------
        ~InPlugin()
        {
            flag = false;
        }
        bool& flag;
    };
    InPlugin const scope(m_in_plugin);
    if (Result<void> const updated = m_plugin->update(p_dt);
        !updated && !finished())
    {
        // A plugin that fails measures nothing any more: its numbers would
        // give a verdict on nothing.
        m_error = updated.error();
        finish(Outcome::PluginFailed);
    }
}

// ----------------------------------------------------------------------------
void Simulation::advance(Seconds p_dt)
{
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        throw std::invalid_argument(
            "Simulation requires a finite positive period");
    }
    Seconds const before = time();
    Seconds const elapsed = m_mission.sinceLastTick(before, p_dt);
    if (!m_mission.suspended() && elapsed.value() > 0.0)
    {
        robotik::require(checkPictures());
        m_faults.update(m_cell.resources(), before, elapsed);
    }
    m_mission.decideAt(before, p_dt);
    auto const moved = m_cell.step(p_dt);
    if (moved == RobotRuntime::StepStatus::NOT_ACTIVE ||
        moved == RobotRuntime::StepStatus::INVALID_PERIOD)
    {
        throw std::runtime_error("Simulation could not advance its cell");
    }
    m_mission.processPictures();
    m_perception->update(m_story.get());
    if (m_mission.suspended())
    {
        return;
    }
    playStory(p_dt);
    m_mission.listen();
    runLogic(p_dt, time() - before);
    settle();
}

// ----------------------------------------------------------------------------
void Simulation::settle()
{
    if (finished())
    {
        return;
    }
    // One measure per step, shared by every condition. The table is kept
    // from step to step: its strings are not allocated again. Nothing to
    // judge (a learning environment): nothing is measured, and the step
    // allocates no memory.
    if (!m_conditions.empty() || !m_stop_when.nodes.empty())
    {
        measure(m_metrics);
    }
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
    else if (m_talk->isDone())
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
    Metrics const final_metrics = metrics();
    m_assertions.conclude(time(),
                          [this, &final_metrics](std::size_t p_condition)
                          {
                              return robotik::evaluate(
                                  m_conditions[p_condition], final_metrics);
                          });
    announceChecks();
    ended(p_outcome);
}

// ----------------------------------------------------------------------------
void Simulation::observe()
{
    m_perception->placeAll();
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
    Result<Condition> condition = compileCondition(p_condition, vocabulary());
    if (!condition)
    {
        Evaluation failed;
        failed.detail = condition.error();
        return failed;
    }
    return robotik::evaluate(condition.value(), metrics());
}

} // namespace robotik
