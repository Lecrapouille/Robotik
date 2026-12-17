// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file EventGraph.hpp
//! How fast a cell repeats its work, and what slows it down, measured on a
//! run.
//!
//! A cell that repeats the same operations (load a machine, machine,
//! unload) is a timed event graph (glossary: event graph): an operation
//! starts when every resource it needs has finished its previous
//! operation. In (max,+) algebra the time between two parts in the steady
//! state, the cycle time, is the largest mean of the circuits of this graph
//! (total duration / tokens). The circuit that reaches it is the critical
//! circuit: the bottleneck. Making an operation outside it faster gains
//! nothing.
//!
//! @ref measureEventGraph builds the graph from what a run did (the
//! chronometer): the operations are the skills that succeeded, their
//! durations are the means of their runs, and each resource gives a circuit
//! through the operations that use it, in the order the run used them. A
//! skill that loads or unloads a machine must reserve the resource of the
//! machine: that is how the graph sees the flow of the parts.
//! @ref analyseEventGraph then computes the cycle time and the critical
//! circuit (Howard algorithm of TimedPetriNetEditor).
//!
//! @par Contract
//! - Promises: plain data and free functions; nothing reads the truth.
//! - Expects: runs of a cell that repeats one pattern; a resource used in a
//!   different order in each cycle gives a graph that only averages it; a
//!   skill run twice in one cycle is one operation (rename one of them).
//! - Errors: none; an analysis without circuit has no cycle time.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"

#include <cstddef>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace tpne
{
class Net;
} // namespace tpne

namespace robotik
{

class SimulatedMission;

// ****************************************************************************
//! A timed event graph: operations joined by places that carry a duration
//! and tokens.
//!
//! @code
//! // M1 machines 10 s, then the arm unloads it in 3 s; one part at a time.
//! robotik::EventGraph graph;
//! graph.operations = { { "Machine(m1)", 10.0_s }, { "Unload(m1)", 3.0_s } };
//! graph.places = { { 0, 1, 0, "m1" }, { 1, 0, 1, "m1" } };
//! robotik::CycleAnalysis const a = robotik::analyseEventGraph(graph);
//! // a.cycle == 13 s, a.bottleneck == "m1"
//! @endcode
// ****************************************************************************
struct EventGraph
{
    //! One operation: a transition of the graph (its start).
    struct Operation
    {
        //! Name of the skill.
        std::string name;
        //! Mean duration of its runs.
        Seconds duration{};
        //! Standard deviation of the durations of its runs.
        Seconds deviation{};
        //! Number of runs measured.
        std::size_t runs = 0U;
    };

    //! A place: @c to starts after @c from has lasted its duration.
    struct Place
    {
        //! Index of the operation before, in @ref operations.
        std::size_t from = 0U;
        //! Index of the operation after.
        std::size_t to = 0U;
        //! Tokens: how many times @c to may start before @c from (1 on the
        //! arc that closes the circuit of a resource).
        std::size_t tokens = 0U;
        //! Resource that makes @c to wait for @c from.
        std::string resource;
    };

    std::vector<Operation> operations;
    std::vector<Place> places;
};

// ****************************************************************************
//! A skill that succeeded, as the chronometer saw it.
// ****************************************************************************
struct TimedRun
{
    //! Name of the skill.
    std::string skill;
    //! Resources it held, as @c robot.device.
    std::vector<std::string> resources;
    //! Start of the run (resources acquired).
    Seconds start{};
    //! End of the run.
    Seconds end{};
};

// ****************************************************************************
//! What @ref analyseEventGraph found.
// ****************************************************************************
struct CycleAnalysis
{
    //! Time between two cycles in the steady state; nothing when the graph
    //! has no circuit (nothing repeats).
    std::optional<Seconds> cycle;
    //! Places of the critical circuit, as indexes in EventGraph::places,
    //! in the order of the circuit.
    std::vector<std::size_t> critical;
    //! Resources the critical circuit crosses, the one with the most time
    //! in it first.
    std::vector<std::string> critical_resources;
    //! The resource whose own circuit reaches the cycle time: buy a faster
    //! one. Empty when only a circuit across several resources reaches it:
    //! then the order of the work is the limit (a robot that waits in front
    //! of a machine), not one machine.
    std::string bottleneck;
    //! Operations of a circuit without token, in order: this circuit can
    //! never start, the cell blocks. Empty when every circuit has a token.
    std::vector<std::size_t> blocked;
};

// ----------------------------------------------------------------------------
//! Builds the event graph of a run (the chronometer).
//! @param p_runs Runs that succeeded, in any order.
//! @param p_snapshot Instant whose state gives the tokens: take one in the
//!   steady state, after the first cycles (the middle of the run).
//! @return Operations sorted by name; places of every resource circuit.
// ----------------------------------------------------------------------------
[[nodiscard]] EventGraph measureEventGraph(std::span<TimedRun const> p_runs,
                                           Seconds p_snapshot);

// ----------------------------------------------------------------------------
//! The runs of the skills that succeeded in a mission, with the resources
//! they held: what @ref measureEventGraph reads.
//! @param p_mission A mission that ran.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<TimedRun>
timedRuns(SimulatedMission const& p_mission);

// ----------------------------------------------------------------------------
//! Cycle time, critical circuit and blocking circuit of an event graph.
//! @param p_graph Graph to analyse.
// ----------------------------------------------------------------------------
[[nodiscard]] CycleAnalysis analyseEventGraph(EventGraph const& p_graph);

// ****************************************************************************
//! What the chronometer measured on a mission: the runs, the graph built
//! from them and its analysis. robotik-run --flowshop prints it, the
//! Flowshop view of robotik-sim draws it.
// ****************************************************************************
struct CellTiming
{
    //! The skills that succeeded, by start (the Gantt chart).
    std::vector<TimedRun> runs;
    //! The event graph of these runs.
    EventGraph graph;
    //! Cycle time and critical circuit of the graph.
    CycleAnalysis analysis;
};

// ----------------------------------------------------------------------------
//! The chronometer on a mission that ran: @ref timedRuns, then
//! @ref measureEventGraph with the tokens of the middle of the run, then
//! @ref analyseEventGraph.
//! @code
//! robotik::CellTiming const timing = robotik::measureCell(simulation.mission());
//! if (timing.analysis.cycle)
//!     std::cout << 3600.0 / timing.analysis.cycle->value() << " parts per hour\n";
//! @endcode
//! @param p_mission A mission that ran several cycles.
// ----------------------------------------------------------------------------
[[nodiscard]] CellTiming measureCell(SimulatedMission const& p_mission);

// ----------------------------------------------------------------------------
//! The graph as a timed event graph of TimedPetriNetEditor, to draw it:
//! transition i is operation i, place j is place j, so that arcs of a
//! place of CycleAnalysis::critical are found by its index. The
//! operations are laid out on a circle.
//! @param p_graph Graph to convert.
// ----------------------------------------------------------------------------
[[nodiscard]] tpne::Net toPetriNet(EventGraph const& p_graph);

// ----------------------------------------------------------------------------
//! Writes the graph as a timed event graph of TimedPetriNetEditor (JSON):
//! open it in the editor to see the Gantt chart and the critical circuit.
//! @param p_graph Graph to write.
//! @param p_file File to write, usually @c x.json.
//! @return A failure when the file cannot be written.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<void> writeEventGraph(EventGraph const& p_graph,
                                           std::filesystem::path const& p_file);

} // namespace robotik
