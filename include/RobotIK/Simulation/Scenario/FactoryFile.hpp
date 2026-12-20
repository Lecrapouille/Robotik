// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file FactoryFile.hpp
//! Reads a factory file: several cells, each a scenario of its own, joined
//! by buffers that carry the parts from one cell to the next.
//!
//! A factory is a line of robotic cells: a cell loads the part, the next
//! one welds it, the last one packs it. Each cell keeps its own physics,
//! robots, beliefs and controller (its scenario). Between two cells a
//! buffer (a conveyor, a shelf) holds a few parts for some time.
//!
//! @code
//! factory:
//!   id: line
//!   parts: 4                   # the job: the sources start 4 parts
//!   timeout: 120
//!   cells:
//!     - { id: load, scenario: scenarios/load.scenario.yaml, cycle: 6 }
//!     - { id: weld, scenario: scenarios/weld.scenario.yaml, cycle: 9 }
//!   buffers:
//!     - { id: belt, from: load, to: weld, capacity: 2, transit: 3 }
//!   assertions:
//!     - (== factory.produced 4)
//! @endcode
//!
//! The same line is a flowshop (doc/concepts/11-cells-and-factories.md): each cell
//! and each buffer is a machine, the parts are the pallets. @ref
//! cycleTime gives its nominal cycle time (max-plus algebra), and @ref
//! writeFlowshop the table that TimedPetriNetEditor reads to draw its
//! Gantt chart and its critical circuit.
//!
//! @par Contract
//! - Promises: @ref loadFactory returns a @c Result; the factory is checked
//!   (ids, buffer ends, one input and one output buffer per cell at most,
//!   no loop).
//! - Expects: paths start at the package root (PackagePath.hpp).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"

#include <cstddef>
#include <filesystem>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! What a factory file describes: the cells, the buffers between them, the
//! job and the verdict.
//!
//! @code
//! robotik::FactoryDesc line;
//! line.id = "line";
//! line.parts = 2;
//! line.cells = { { "load", "scenarios/load.scenario.yaml", 6.0_s },
//!                { "weld", "scenarios/weld.scenario.yaml", 9.0_s } };
//! line.buffers = { { "belt", "load", "weld", 2U, 3.0_s } };
//! auto const cycle = robotik::cycleTime(line); // 9 s: the welding cell
//! @endcode
// ****************************************************************************
struct FactoryDesc
{
    // ************************************************************************
    //! One cell: a scenario run on its own physics.
    // ************************************************************************
    struct Cell
    {
        //! Cell id, unique in the factory; prefix of its metrics.
        std::string id;
        //! Scenario of the cell (a scenario of a plugin package).
        std::filesystem::path scenario;
        //! Nominal time the cell works on one part; zero when unknown. Only
        //! the cycle time and the flowshop table read it.
        Seconds cycle{};
    };

    // ************************************************************************
    //! A buffer: parts leave the cell @ref from, wait @ref transit, then
    //! the cell @ref to may take them.
    // ************************************************************************
    struct Buffer
    {
        //! Buffer id, unique among the cells and the buffers.
        std::string id;
        //! Cell that puts the parts in.
        std::string from;
        //! Cell that takes them out.
        std::string to;
        //! Parts it holds at most, moving or waiting.
        std::size_t capacity = 1U;
        //! Time from one end to the other (a conveyor); zero for a shelf.
        Seconds transit{};
    };

    //! Factory id.
    std::string id;
    //! Free text for the user.
    std::string description;
    //! File it was read from.
    std::filesystem::path file;
    //! The cells, in file order.
    std::vector<Cell> cells;
    //! The buffers, in file order.
    std::vector<Buffer> buffers;
    //! The job: parts the source cells (no input buffer) may start; zero
    //! for no limit.
    std::size_t parts = 0U;
    //! Parts in the line at once, for the cycle time (pallets of a
    //! flowshop); zero: one per cell plus the capacity of the buffers.
    std::size_t pallets = 0U;
    //! The run ends after this simulated time; zero: when the job is done.
    Seconds timeout{};
    //! Assertions on the metrics of the factory (@c factory.produced,
    //! @c <cell>.parts_out, @c <buffer>.level ...).
    std::vector<AssertionSpec> assertions;
};

// ----------------------------------------------------------------------------
//! Reads a factory file (its root holds @c factory:).
//! @param p_path A @c x.factory.yaml file of a plugin package.
//! @return The checked factory; the error names the file and the field.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<FactoryDesc>
loadFactory(std::filesystem::path const& p_path);

// ----------------------------------------------------------------------------
//! Checks a factory written in C++ or read from a file: unique ids, buffer
//! ends among the cells, at most one input and one output buffer per cell,
//! no loop, a capacity of one part or more.
//! @param p_factory The factory.
//! @return Success, or the first mistake.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> validate(FactoryDesc const& p_factory);

// ----------------------------------------------------------------------------
//! The cells of a factory that is one line (each cell feeds the next), in
//! the order of the parts.
//! @param p_factory A checked factory.
//! @return The indexes of the cells, from the source to the sink; empty when
//!   the factory is not one line (two sources, a cell alone apart).
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<std::size_t> lineOf(FactoryDesc const& p_factory);

// ----------------------------------------------------------------------------
//! Nominal cycle time of a line: the time between two parts at its end
//! once it runs at full speed. In max-plus algebra it is the largest mean
//! of a circuit of the timed event graph of the flowshop: each cell alone
//! (its @c cycle), each buffer alone (@c transit over @c capacity) and the
//! tour of a pallet (the sum of every time over @ref FactoryDesc::pallets).
//! @param p_factory A checked factory.
//! @return The cycle time, or none when the factory is not one line or a
//!   cell has no @c cycle.
// ----------------------------------------------------------------------------
[[nodiscard]] std::optional<Seconds> cycleTime(FactoryDesc const& p_factory);

// ****************************************************************************
//! A line as a flowshop table: one row per machine (a cell, or a buffer
//! seen as a machine with one unit per place), the time it works on a part.
//! Every part takes the rows from the top to the bottom; @ref pallets parts
//! are in the line at once. @ref writeFlowshop writes it, the simulator
//! draws it.
//!
//! @code
//! // tests/Scenario/TestFactory.cpp: load (0.5 s) --belt (1 part, 0.3 s)--> weld (1 s)
//! robotik::FlowshopTable const table = robotik::require(robotik::flowshopOf(desc));
//! // table.rows: load 0.5 s, belt 0.3 s (buffer, 1 unit), weld 1 s; 3 pallets
//! @endcode
// ****************************************************************************
struct FlowshopTable
{
    //! One machine of the line.
    struct Row
    {
        //! Id of the cell or of the buffer.
        std::string machine;
        //! True for a buffer (a conveyor or a shelf), false for a cell.
        bool buffer = false;
        //! Parts the machine works on at the same time: 1 for a cell, the
        //! capacity of a buffer.
        std::size_t units = 1U;
        //! Time a part stays on it: the @c cycle of a cell, the
        //! @c transit of a buffer.
        Seconds time{};
    };

    //! The machines, from the source to the sink.
    std::vector<Row> rows;
    //! Parts in the line at once (FactoryDesc::pallets, or its default).
    std::size_t pallets = 1U;
};

// ----------------------------------------------------------------------------
//! The flowshop table of a line.
//! @param p_factory A checked factory.
//! @return The table, or why the factory is no flowshop (not one line, a
//!   cell without @c cycle).
// ----------------------------------------------------------------------------
[[nodiscard]] Result<FlowshopTable> flowshopOf(FactoryDesc const& p_factory);

// ----------------------------------------------------------------------------
//! Writes the line as a flowshop table (CSV, @c .flowshop) that
//! TimedPetriNetEditor opens: one machine row per cell and per buffer
//! (@c Name*n: n units), one pallet column, the times in the cells.
//! @param p_factory A checked factory that is one line.
//! @param p_output Where to write the table.
//! @return Success, or why the factory is no flowshop (not one line, a
//!   cell without @c cycle).
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> writeFlowshop(FactoryDesc const& p_factory,
                                         std::ostream& p_output);

} // namespace robotik
