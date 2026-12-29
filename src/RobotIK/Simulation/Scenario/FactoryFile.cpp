// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/FactoryFile.hpp"

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

#include <algorithm>
#include <map>
#include <ostream>
#include <set>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Reads one entry of @c cells:.
static Result<FactoryDesc::Cell> readCell(std::filesystem::path const& p_root,
                                          ConfigNode const& p_node)
{
    FactoryDesc::Cell cell;
    std::string const where = "cell '" + p_node.text("id") + "'";
    ROBOTIK_TRY(p_node.read(where,
                            { { "id", cell.id },
                              { "scenario", cell.scenario, fileOf(p_root) },
                              { "cycle", cell.cycle } }));
    if (cell.scenario.empty())
    {
        return failure(where + ": scenario is required");
    }
    return cell;
}

// -----------------------------------------------------------------------------
//! Reads one entry of @c buffers:.
static Result<FactoryDesc::Buffer> readBuffer(ConfigNode const& p_node)
{
    FactoryDesc::Buffer buffer;
    ROBOTIK_TRY(p_node.read("buffer '" + p_node.text("id") + "'",
                            { { "id", buffer.id },
                              { "from", buffer.from },
                              { "to", buffer.to },
                              { "capacity", buffer.capacity },
                              { "transit", buffer.transit } }));
    return buffer;
}

// -----------------------------------------------------------------------------
//! Reads the @c factory: section of @p p_document.
static Result<void> readFactory(FactoryDesc& p_factory,
                                ConfigNode const& p_document)
{
    ConfigNode const& node = p_document.at("factory");
    if (!node.isMap())
    {
        return failure("no 'factory:' section");
    }
    ROBOTIK_TRY_LET(root, packageRoot(p_factory.file));
    ROBOTIK_TRY(p_document.read("file", { "factory" }));
    ROBOTIK_TRY(
        node.read("factory",
                  { { "id", p_factory.id },
                    { "description", p_factory.description },
                    { "parts", p_factory.parts },
                    { "pallets", p_factory.pallets },
                    { "timeout", p_factory.timeout },
                    { "cells",
                      p_factory.cells,
                      each([&](ConfigNode const& p_cell)
                           { return readCell(root, p_cell); }) },
                    { "buffers", p_factory.buffers, each(readBuffer) },
                    { "assertions", p_factory.assertions, readAssertions } }));
    if (p_factory.id.empty())
    {
        return failure("factory.id is required");
    }
    if (!node.at("cells").isSequence())
    {
        return failure("factory.cells must be a list");
    }
    return validate(p_factory);
}

// -----------------------------------------------------------------------------
Result<FactoryDesc> loadFactory(std::filesystem::path const& p_path)
{
    FactoryDesc factory;
    factory.file = std::filesystem::absolute(p_path).lexically_normal();
    ROBOTIK_TRY_LET(document, ConfigNode::load(factory.file));
    ROBOTIK_TRY(within(factory.file.string(), readFactory(factory, document)));
    return factory;
}

// -----------------------------------------------------------------------------
//! Index of cell @p p_id, or the number of cells when there is none.
static std::size_t cellIndex(FactoryDesc const& p_factory,
                             std::string_view p_id)
{
    auto const found = std::ranges::find(
        p_factory.cells, p_id, &FactoryDesc::Cell::id);
    return static_cast<std::size_t>(found - p_factory.cells.begin());
}

// -----------------------------------------------------------------------------
Result<void> validate(FactoryDesc const& p_factory)
{
    if (p_factory.cells.empty())
    {
        return failure("a factory needs at least one cell");
    }
    std::set<std::string, std::less<>> ids;
    auto unique = [&ids](std::string const& p_id,
                         char const* p_kind) -> Result<void>
    {
        if (p_id.empty() || p_id.find('.') != std::string::npos)
        {
            return failure(std::string("every ") + p_kind +
                           " needs an id without '.'");
        }
        if (!ids.insert(p_id).second)
        {
            return failure("id '" + p_id + "' is used twice");
        }
        return success();
    };
    for (FactoryDesc::Cell const& cell : p_factory.cells)
    {
        ROBOTIK_TRY(unique(cell.id, "cell"));
        if (cell.cycle.value() < 0.0)
        {
            return failure("cell '" + cell.id + "': cycle is negative");
        }
    }
    // One input and one output buffer per cell: a cell reads how many
    // parts wait for it and how much room is left after it.
    std::map<std::string, std::string, std::less<>> inputs;
    std::map<std::string, std::string, std::less<>> outputs;
    for (FactoryDesc::Buffer const& buffer : p_factory.buffers)
    {
        ROBOTIK_TRY(unique(buffer.id, "buffer"));
        std::string const where = "buffer '" + buffer.id + "'";
        if (cellIndex(p_factory, buffer.from) == p_factory.cells.size() ||
            cellIndex(p_factory, buffer.to) == p_factory.cells.size())
        {
            return failure(where + ": from and to name cells of the factory");
        }
        if (buffer.from == buffer.to)
        {
            return failure(where + ": a buffer joins two cells");
        }
        if (buffer.capacity == 0U)
        {
            return failure(where + ": capacity is one part or more");
        }
        if (buffer.transit.value() < 0.0)
        {
            return failure(where + ": transit is negative");
        }
        if (!outputs.emplace(buffer.from, buffer.id).second)
        {
            return failure(where + ": cell '" + buffer.from +
                           "' already puts its parts in '" +
                           outputs[buffer.from] + "'");
        }
        if (!inputs.emplace(buffer.to, buffer.id).second)
        {
            return failure(where + ": cell '" + buffer.to +
                           "' already takes its parts from '" +
                           inputs[buffer.to] + "'");
        }
    }
    // No loop: follow the output buffers from each cell.
    for (FactoryDesc::Cell const& cell : p_factory.cells)
    {
        std::string at = cell.id;
        for (std::size_t hops = 0; hops <= p_factory.cells.size(); ++hops)
        {
            auto const next = outputs.find(at);
            if (next == outputs.end())
            {
                break;
            }
            auto const buffer = std::ranges::find(
                p_factory.buffers, next->second, &FactoryDesc::Buffer::id);
            at = buffer->to;
            if (at == cell.id)
            {
                return failure("cell '" + cell.id +
                               "' gets back its own parts: no loop");
            }
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
std::vector<std::size_t> lineOf(FactoryDesc const& p_factory)
{
    std::vector<std::size_t> line;
    std::vector<std::size_t> sources;
    for (std::size_t i = 0; i < p_factory.cells.size(); ++i)
    {
        bool const fed = std::ranges::any_of(
            p_factory.buffers,
            [&](FactoryDesc::Buffer const& p_buffer) noexcept
            { return p_buffer.to == p_factory.cells[i].id; });
        if (!fed)
        {
            sources.push_back(i);
        }
    }
    if (sources.size() != 1U)
    {
        return {};
    }
    std::size_t at = sources.front();
    line.push_back(at);
    for (;;)
    {
        auto const next = std::ranges::find(p_factory.buffers,
                                             p_factory.cells[at].id,
                                             &FactoryDesc::Buffer::from);
        if (next == p_factory.buffers.end())
        {
            break;
        }
        at = cellIndex(p_factory, next->to);
        line.push_back(at);
    }
    if (line.size() != p_factory.cells.size())
    {
        return {};
    }
    return line;
}

// -----------------------------------------------------------------------------
//! The buffer after cell @p p_cell, or null for the last cell.
static FactoryDesc::Buffer const* outputOf(FactoryDesc const& p_factory,
                                           std::string_view p_cell)
{
    auto const found =
        std::ranges::find(p_factory.buffers, p_cell, &FactoryDesc::Buffer::from);
    return found == p_factory.buffers.end() ? nullptr : &*found;
}

// -----------------------------------------------------------------------------
//! Parts in the line at once: the pallets, else one per cell and the room
//! of every buffer.
static std::size_t palletsOf(FactoryDesc const& p_factory)
{
    if (p_factory.pallets > 0U)
    {
        return p_factory.pallets;
    }
    std::size_t pallets = p_factory.cells.size();
    for (FactoryDesc::Buffer const& buffer : p_factory.buffers)
    {
        pallets += buffer.capacity;
    }
    return pallets;
}

// -----------------------------------------------------------------------------
std::optional<Seconds> cycleTime(FactoryDesc const& p_factory)
{
    std::vector<std::size_t> const line = lineOf(p_factory);
    if (line.empty())
    {
        return std::nullopt;
    }
    // The circuits of the timed event graph: each cell, each buffer (its
    // places work in parallel), and the tour of a pallet.
    double slowest = 0.0;
    double tour = 0.0;
    for (std::size_t const index : line)
    {
        FactoryDesc::Cell const& cell = p_factory.cells[index];
        if (!(cell.cycle.value() > 0.0))
        {
            return std::nullopt;
        }
        slowest = std::max(slowest, cell.cycle.value());
        tour += cell.cycle.value();
        if (FactoryDesc::Buffer const* buffer = outputOf(p_factory, cell.id))
        {
            slowest = std::max(slowest,
                               buffer->transit.value() /
                                   static_cast<double>(buffer->capacity));
            tour += buffer->transit.value();
        }
    }
    double const pallets = static_cast<double>(palletsOf(p_factory));
    return Seconds(std::max(slowest, tour / pallets));
}

// -----------------------------------------------------------------------------
Result<FlowshopTable> flowshopOf(FactoryDesc const& p_factory)
{
    std::vector<std::size_t> const line = lineOf(p_factory);
    if (line.empty())
    {
        return failure("factory '" + p_factory.id +
                       "' is not one line: no flowshop");
    }
    FlowshopTable table;
    table.pallets = palletsOf(p_factory);
    for (std::size_t const index : line)
    {
        FactoryDesc::Cell const& cell = p_factory.cells[index];
        if (!(cell.cycle.value() > 0.0))
        {
            return failure("cell '" + cell.id + "' has no cycle: no flowshop");
        }
        table.rows.push_back({ cell.id, false, 1U, cell.cycle });
        if (FactoryDesc::Buffer const* buffer = outputOf(p_factory, cell.id))
        {
            table.rows.push_back(
                { buffer->id, true, buffer->capacity, buffer->transit });
        }
    }
    return table;
}

// -----------------------------------------------------------------------------
Result<void> writeFlowshop(FactoryDesc const& p_factory, std::ostream& p_output)
{
    ROBOTIK_TRY_LET(table, flowshopOf(p_factory));
    p_output << "# Flowshop of the factory '" << p_factory.id
             << "' (RobotIK " << p_factory.file.filename().string() << ").\n"
             << "# Rows: the machines (cells and buffers, Name*n: n units).\n"
             << "# Column: the pallets that carry the parts.\n"
             << "# Cells: the time each machine works on a part (s).\n"
             << "machine\\pallet,parts*" << table.pallets << '\n';
    for (FlowshopTable::Row const& row : table.rows)
    {
        p_output << row.machine;
        if (row.buffer)
        {
            p_output << '*' << row.units;
        }
        p_output << ',' << row.time.value() << '\n';
    }
    return success();
}

} // namespace robotik
