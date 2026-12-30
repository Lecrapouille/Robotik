// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Factory.hpp
//! Runs a factory: several cells, each with its own physics, robots and
//! beliefs, stepped on one clock, and the buffers that carry the parts from
//! one cell to the next (FactoryFile.hpp).
//!
//! Why: one cell cannot show the throughput of a line. A slow station
//! upstream starves the next one, and a full buffer blocks the station
//! before it. The factory runs each cell as its own scenario, and joins them
//! only by buffers of parts, as on a real line: a cell knows the parts
//! waiting and the room downstream, never the truth of another cell
//! (doc/concepts/11-cells-and-factories.md).
//!
//! @par Contract
//! - Promises: every cell moves by the same @c dt at each step, and the
//!   factory checks that their clocks agree; a buffer never gives a part before
//!   its transit time, nor holds more than its capacity; the order of the cells
//!   in the file changes nothing; the verdicts of the factory are frozen when
//!   the run ends.
//! - Expects: the scenario logic of a cell publishes the metrics
//!   @c factory.parts_in and @c factory.parts_out (counters) and reads the
//!   facts @c parts_waiting and @c output_room of its beliefs.
//! - Errors: @ref Factory::open returns a @c Result (a file, a cell or an
//!   assertion that cannot be loaded, a cell whose plugin or whose simulator
//!   sets its own pace). A cell that fails during the run ends the factory: it
//!   does not pass, and @c outcome names the cell.
//! - Limits: only in robotik-run, not in the simulator window; no seed per
//!   run and no run report (each cell uses the seed of its scenario).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Condition.hpp"
#include "RobotIK/Common/Metrics.hpp"
#include "RobotIK/Simulation/Scenario/Assertions.hpp"
#include "RobotIK/Simulation/Scenario/FactoryFile.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <cstddef>
#include <deque>
#include <filesystem>
#include <string_view>
#include <vector>

namespace robotik
{

class Beliefs;

// ****************************************************************************
//! A line of robotic cells joined by buffers, run as one job.
//!
//! A real factory is several cells: one loads the part, the next welds it.
//! Each cell is a scenario that already runs alone; the factory runs them
//! side by side and moves the parts between them. It does not share a
//! physics between cells: a part leaves a cell into a buffer, waits its
//! transit time, and the next cell takes it. Cells that touch each other
//! physically are one cell (one world file).
//!
//! The factory and the cells talk as a line controller talks to its cells
//! on the network, not through the truth:
//! - before each step, the factory writes in the beliefs of each cell
//!   @c (memory parts_waiting) (parts it may take now) and
//!   @c (memory output_room) (parts it may put out);
//! - after the step, it reads the metrics @c factory.parts_in and
//!   @c factory.parts_out of each cell (how many parts it took and put
//!   out since the reset), and moves the parts.
//!
//! A cell that takes a part nobody gave, or puts one where there is no
//! room, counts as an error (@c factory.errors): its logic did not read
//! its beliefs. Pass or fail comes from the assertions of the factory file
//! on its metrics:
//!
//! | Metric | Meaning |
//! |--------|---------|
//! | @c time | simulated time since the start |
//! | @c factory.started, @c factory.produced | parts the sources took, the sinks put out |
//! | @c factory.wip | parts between the sources and the sinks |
//! | @c factory.throughput | parts out per second since the start |
//! | @c factory.cycle | nominal cycle time of the line (@ref cycleTime), when known |
//! | @c factory.errors | parts taken or put out against the beliefs |
//! | @c <cell>.parts_in, @c <cell>.parts_out | the counters of a cell |
//! | @c <buffer>.level, @c <buffer>.ready | parts in a buffer, those at its end |
//!
//! @code
//! // tests/Package/TestFactory.cpp
//! ROBOTIK_TRY_LET(factory, robotik::Factory::open(line, std::move(cells)));
//! while (!factory.isFinished())
//!     factory.step(robotik::Seconds(0.01));
//! bool const ok = factory.isPassed();
//! @endcode
// ****************************************************************************
class Factory final: private compages::NotCopiable
{
public:

    //! Fact of the beliefs of a cell: parts it may take now.
    static constexpr std::string_view WAITING = "parts_waiting";
    //! Fact of the beliefs of a cell: parts it may put out now.
    static constexpr std::string_view ROOM = "output_room";
    //! Metric of a cell: parts it took since the reset.
    static constexpr std::string_view PARTS_IN = "factory.parts_in";
    //! Metric of a cell: parts it put out since the reset.
    static constexpr std::string_view PARTS_OUT = "factory.parts_out";
    //! What a source or a sink sees for a side without a buffer: no limit.
    static constexpr double UNLIMITED = 1.0e6;

    // -------------------------------------------------------------------------
    //! Can this station take one part now? A standalone station has no
    //! @ref WAITING fact and assumes an unlimited supply. Zero means wait.
    // -------------------------------------------------------------------------
    [[nodiscard]] static bool hasPart(Beliefs const& p_beliefs);

    // -------------------------------------------------------------------------
    //! Can this station release one finished part? A missing @ref ROOM
    //! fact means an unrestricted output. Zero means hold the part.
    // -------------------------------------------------------------------------
    [[nodiscard]] static bool hasRoom(Beliefs const& p_beliefs);

    // -------------------------------------------------------------------------
    //! Opens a factory file: each cell is the scenario of a plugin package
    //! (@ref Simulation::openPlugin), headless.
    //! @param p_file A @c x.factory.yaml file.
    //! @param p_plugins One more package, or folder of packages, to search;
    //!   empty for the standard folders only.
    //! @return The factory, or why a file, a plugin or a cell is wrong.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<Factory>
    open(std::filesystem::path const& p_file,
         std::filesystem::path const& p_plugins = {});

    // -------------------------------------------------------------------------
    //! Builds a factory from cells already opened (a test, a program that
    //! builds its scenarios in C++).
    //! @param p_desc The factory; its cells in the same order as @p p_cells.
    //! @param p_cells One simulation per cell of @p p_desc.
    //! @return The factory, or why the description or an assertion is wrong.
    // -------------------------------------------------------------------------
    [[nodiscard]] static Result<Factory>
    open(FactoryDesc p_desc, std::vector<std::unique_ptr<Simulation>> p_cells);

    Factory(Factory&&) = default;
    Factory& operator=(Factory&&) = delete;
    ~Factory() = default;

    // -------------------------------------------------------------------------
    //! One step of every cell, then the parts move and the assertions are
    //! judged. Ends the run when the job is done, at the timeout, or when
    //! an assertion marked @c stop fails.
    //! @param p_dt Duration of the step, the same for every cell.
    // -------------------------------------------------------------------------
    void step(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Ends the run now (the host's own limit): pending assertions get their
    //! final verdict. No effect on a finished run.
    // -------------------------------------------------------------------------
    void conclude();

    // -------------------------------------------------------------------------
    //! @param p_id Cell id, written in C++.
    //! @return The simulation of the cell.
    //! @throws std::invalid_argument when the factory has no such cell.
    // -------------------------------------------------------------------------
    [[nodiscard]] Simulation& requireCell(std::string_view p_id);

    //! @return The metrics of the factory now (table of the class comment).
    [[nodiscard]] Metrics metrics() const;

    //! @return True once the run ended (the job done, a timeout, a stop).
    [[nodiscard]] bool isFinished() const
    {
        return m_finished;
    }

    //! @return True when the run ended and every assertion of the factory
    //!   file passed.
    [[nodiscard]] bool isPassed() const
    {
        return m_finished && !m_broken && m_assertions.passed();
    }

    //! @return The assertions of the factory file with their verdicts.
    [[nodiscard]] std::vector<Check> const& checks() const
    {
        return m_assertions.checks();
    }

    //! @return What the factory was built from.
    [[nodiscard]] FactoryDesc const& desc() const
    {
        return m_desc;
    }

    //! @return Simulated time since the start, the same in every cell.
    [[nodiscard]] Seconds time() const
    {
        return m_time;
    }

    //! @return Why the run ended, in words; empty while it runs.
    [[nodiscard]] std::string const& outcome() const
    {
        return m_outcome;
    }

private:

    //! @ref UNLIMITED, as a count of parts.
    static constexpr std::size_t NO_LIMIT = static_cast<std::size_t>(UNLIMITED);
    //! No buffer.
    static constexpr std::size_t NONE = static_cast<std::size_t>(-1);

    // ************************************************************************
    //! What moves in one buffer of @ref m_desc.
    // ************************************************************************
    struct Flow
    {
        //! Index of the cell that puts the parts in.
        std::size_t from = 0U;
        //! Index of the cell that takes them out.
        std::size_t to = 0U;
        //! The time each part in the buffer reaches its end, oldest first.
        std::deque<Seconds> parts{};
    };

    // ************************************************************************
    //! The counters of one cell.
    // ************************************************************************
    struct Counters
    {
        //! Last @ref PARTS_IN read.
        double parts_in = 0.0;
        //! Last @ref PARTS_OUT read.
        double parts_out = 0.0;
        //! Parts it was told it may take in this step (@ref WAITING).
        std::size_t waiting = 0U;
        //! Parts it was told it may put out in this step (@ref ROOM).
        std::size_t room = 0U;
        //! Index of its input buffer in @ref m_flows, or none.
        std::size_t input = NONE;
        //! Index of its output buffer in @ref m_flows, or none.
        std::size_t output = NONE;
    };

    Factory() = default;

    //! Writes @ref WAITING and @ref ROOM in the beliefs of every cell.
    void tell();
    //! Reads the counters of every cell and moves the parts: what they took
    //! first, then what they put out.
    void move();
    //! Takes the parts that cell @p p_cell took out of its input.
    void take(std::size_t p_cell, std::size_t p_count);
    //! Puts the parts that cell @p p_cell gave in its output.
    void put(std::size_t p_cell, std::size_t p_count);
    //! @return Why a cell cannot go on with the others; empty when all can.
    [[nodiscard]] std::string findBroken(Seconds p_dt) const;
    //! Parts at the end of buffer @p p_flow now.
    [[nodiscard]] std::size_t countReady(Flow const& p_flow) const;
    //! Judges the assertions and ends the run when a rule says so.
    void settle();
    //! Ends the run with @p p_why.
    void finish(std::string p_why);

    //! What the factory was built from.
    FactoryDesc m_desc;
    //! One simulation per cell, in the order of @ref FactoryDesc::cells.
    std::vector<std::unique_ptr<Simulation>> m_cells;
    //! One per buffer, in the order of @ref FactoryDesc::buffers.
    std::vector<Flow> m_flows;
    //! One per cell.
    std::vector<Counters> m_counters;
    //! Judges the assertions of the factory file.
    AssertionEngine m_assertions;
    //! Their conditions, compiled once.
    std::vector<Condition> m_conditions;
    //! Simulated time since the start.
    Seconds m_time{};
    //! Parts the sources took.
    std::size_t m_started = 0U;
    //! Parts the sinks put out.
    std::size_t m_produced = 0U;
    //! Parts taken or put out against the beliefs.
    std::size_t m_errors = 0U;
    //! A cell failed, or left the common clock.
    bool m_broken = false;
    //! The run ended.
    bool m_finished = false;
    //! Why the run ended.
    std::string m_outcome;
};

} // namespace robotik
