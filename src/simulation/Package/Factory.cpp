// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Factory.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace robotik
{

// -----------------------------------------------------------------------------
//! An absent input buffer supplies parts on demand.
bool Factory::hasPart(Beliefs const& p_beliefs)
{
    return p_beliefs.recall(WAITING).value_or(UNLIMITED) >= 1.0;
}

// -----------------------------------------------------------------------------
//! An absent output buffer accepts every finished part.
bool Factory::hasRoom(Beliefs const& p_beliefs)
{
    return p_beliefs.recall(ROOM).value_or(UNLIMITED) >= 1.0;
}

// -----------------------------------------------------------------------------
Result<Factory> Factory::open(std::filesystem::path const& p_file,
                              std::filesystem::path const& p_plugins)
{
    ROBOTIK_TRY_LET(desc, loadFactory(p_file));
    std::vector<std::unique_ptr<Simulation>> cells;
    cells.reserve(desc.cells.size());
    for (FactoryDesc::Cell const& cell : desc.cells)
    {
        Simulation::PluginSetup setup;
        setup.plugins = p_plugins;
        ROBOTIK_TRY_LET(opened,
                        within(desc.file.string() + ", cell '" + cell.id + "'",
                               Simulation::openPlugin(
                                   cell.scenario, std::move(setup))));
        cells.push_back(std::move(opened));
    }
    return open(std::move(desc), std::move(cells));
}

// -----------------------------------------------------------------------------
Result<Factory> Factory::open(FactoryDesc p_desc,
                              std::vector<std::unique_ptr<Simulation>> p_cells)
{
    ROBOTIK_TRY(validate(p_desc));
    if (p_cells.size() != p_desc.cells.size())
    {
        return failure("factory '" + p_desc.id + "': " +
                       std::to_string(p_desc.cells.size()) + " cells, " +
                       std::to_string(p_cells.size()) + " simulations");
    }
    if (std::ranges::any_of(p_cells, [](auto const& p_cell) { return !p_cell; }))
    {
        return failure("factory '" + p_desc.id + "': missing simulation");
    }
    Factory factory;
    factory.m_desc = std::move(p_desc);
    factory.m_cells = std::move(p_cells);
    FactoryDesc const& desc = factory.m_desc;
    factory.m_counters.resize(desc.cells.size());
    for (std::size_t i = 0; i < desc.buffers.size(); ++i)
    {
        auto index = [&desc](std::string const& p_id)
        {
            return static_cast<std::size_t>(
                std::ranges::find(desc.cells, p_id, &FactoryDesc::Cell::id) -
                desc.cells.begin());
        };
        Flow flow;
        flow.from = index(desc.buffers[i].from);
        flow.to = index(desc.buffers[i].to);
        factory.m_counters[flow.from].output = i;
        factory.m_counters[flow.to].input = i;
        factory.m_flows.push_back(std::move(flow));
    }
    // Read the assertions now: a typo stops the load, not the run.
    ConditionVocabulary vocabulary;
    Metrics const names = factory.metrics();
    vocabulary.metrics =
        std::vector<std::string>(names.names().begin(), names.names().end());
    factory.m_assertions = AssertionEngine(desc.assertions);
    for (std::string const& text : factory.m_assertions.conditions())
    {
        Result<Condition> condition = compileCondition(text, vocabulary);
        if (!condition)
        {
            return failure(desc.file.string() + ": assertion " +
                           condition.error());
        }
        factory.m_conditions.push_back(condition.take());
    }
    return factory;
}

// -----------------------------------------------------------------------------
Simulation& Factory::requireCell(std::string_view p_id)
{
    for (std::size_t i = 0; i < m_desc.cells.size(); ++i)
    {
        if (m_desc.cells[i].id == p_id)
        {
            return *m_cells[i];
        }
    }
    throw std::invalid_argument("The factory has no cell '" +
                                std::string(p_id) + "'");
}

// -----------------------------------------------------------------------------
std::size_t Factory::countReady(Flow const& p_flow) const
{
    return static_cast<std::size_t>(std::ranges::count_if(
        p_flow.parts,
        [this](Seconds p_end) noexcept { return p_end <= m_time; }));
}

// -----------------------------------------------------------------------------
void Factory::tell()
{
    for (std::size_t i = 0; i < m_cells.size(); ++i)
    {
        Counters const& counters = m_counters[i];
        double waiting = UNLIMITED;
        if (counters.input != NONE)
        {
            waiting = static_cast<double>(countReady(m_flows[counters.input]));
        }
        else if (m_desc.parts > 0U)
        {
            waiting = static_cast<double>(m_desc.parts - m_started);
        }
        double room = UNLIMITED;
        if (counters.output != NONE)
        {
            room =
                static_cast<double>(m_desc.buffers[counters.output].capacity -
                                    m_flows[counters.output].parts.size());
        }
        Beliefs& beliefs = m_cells[i]->mission().beliefs();
        beliefs.remember(WAITING, waiting);
        beliefs.remember(ROOM, room);
    }
}

// -----------------------------------------------------------------------------
//! Counter @p p_name of a cell; zero while it publishes none.
static double counterOf(Metrics const& p_metrics, std::string_view p_name)
{
    std::optional<double> const value = p_metrics.get(p_name);
    return value ? *value : 0.0;
}

// -----------------------------------------------------------------------------
void Factory::move()
{
    for (std::size_t i = 0; i < m_cells.size(); ++i)
    {
        Counters& counters = m_counters[i];
        Metrics const metrics = m_cells[i]->mission().metrics();
        double const parts_in = counterOf(metrics, PARTS_IN);
        double const parts_out = counterOf(metrics, PARTS_OUT);
        auto const taken = static_cast<std::size_t>(
            std::max(0.0, parts_in - counters.parts_in));
        auto const given = static_cast<std::size_t>(
            std::max(0.0, parts_out - counters.parts_out));
        counters.parts_in = std::max(counters.parts_in, parts_in);
        counters.parts_out = std::max(counters.parts_out, parts_out);

        // What the cell took: the oldest ready parts of its input buffer,
        // or new parts of the job for a source.
        for (std::size_t k = 0; k < taken; ++k)
        {
            if (counters.input == NONE)
            {
                if (m_desc.parts > 0U && m_started >= m_desc.parts)
                {
                    ++m_errors; // More than the job.
                    continue;
                }
                ++m_started;
                continue;
            }
            Flow& flow = m_flows[counters.input];
            if (flow.parts.empty() || flow.parts.front() > m_time)
            {
                ++m_errors; // Nothing was ready for it.
                continue;
            }
            flow.parts.pop_front();
        }
        // What the cell put out: into its output buffer, or out of the
        // factory for a sink.
        for (std::size_t k = 0; k < given; ++k)
        {
            if (counters.output == NONE)
            {
                ++m_produced;
                continue;
            }
            Flow& flow = m_flows[counters.output];
            if (flow.parts.size() >= m_desc.buffers[counters.output].capacity)
            {
                ++m_errors; // No room: the part is lost.
                continue;
            }
            flow.parts.push_back(m_time +
                                 m_desc.buffers[counters.output].transit);
        }
    }
}

// -----------------------------------------------------------------------------
void Factory::step(Seconds p_dt)
{
    tell();
    for (auto& cell : m_cells)
    {
        cell->step(p_dt);
    }
    m_time = m_time + p_dt;
    move();
    settle();
}

// -----------------------------------------------------------------------------
Metrics Factory::metrics() const
{
    Metrics metrics;
    double const time = m_time.value();
    metrics.set("time", time);
    metrics.set("factory.started", static_cast<double>(m_started));
    metrics.set("factory.produced", static_cast<double>(m_produced));
    metrics.set(
        "factory.wip",
        static_cast<double>(m_started - std::min(m_started, m_produced)));
    metrics.set("factory.throughput",
                time > 0.0 ? static_cast<double>(m_produced) / time : 0.0);
    metrics.set("factory.errors", static_cast<double>(m_errors));
    if (std::optional<Seconds> const cycle = cycleTime(m_desc))
    {
        metrics.set("factory.cycle", cycle->value());
    }
    for (std::size_t i = 0; i < m_desc.cells.size(); ++i)
    {
        std::string const& id = m_desc.cells[i].id;
        metrics.set(id + ".parts_in", m_counters[i].parts_in);
        metrics.set(id + ".parts_out", m_counters[i].parts_out);
    }
    for (std::size_t i = 0; i < m_desc.buffers.size(); ++i)
    {
        std::string const& id = m_desc.buffers[i].id;
        metrics.set(id + ".level",
                    static_cast<double>(m_flows[i].parts.size()));
        metrics.set(id + ".ready", static_cast<double>(countReady(m_flows[i])));
    }
    return metrics;
}

// -----------------------------------------------------------------------------
void Factory::settle()
{
    if (m_finished)
    {
        return;
    }
    Metrics const metrics = this->metrics();
    m_assertions.update(
        m_time,
        [this, &metrics](std::size_t p_condition)
        { return evaluate(m_conditions[p_condition], metrics); });
    if (m_desc.parts > 0U && m_produced >= m_desc.parts)
    {
        finish("job done");
    }
    else if (m_assertions.stopRequested())
    {
        finish("assertion failed");
    }
    else if (m_desc.timeout.value() > 0.0 && m_time >= m_desc.timeout)
    {
        finish("timeout");
    }
}

// -----------------------------------------------------------------------------
void Factory::finish(std::string p_why)
{
    Metrics const metrics = this->metrics();
    m_assertions.conclude(
        m_time,
        [this, &metrics](std::size_t p_condition)
        { return evaluate(m_conditions[p_condition], metrics); });
    for (auto& cell : m_cells)
    {
        cell->conclude();
    }
    m_finished = true;
    m_outcome = std::move(p_why);
}

// -----------------------------------------------------------------------------
void Factory::conclude()
{
    if (!m_finished)
    {
        finish("interrupted");
    }
}

} // namespace robotik
