// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ExternalRuns.hpp
//! Plays the runs of a scenario or of an experiment with another simulator,
//! one after the other, on one connection
//! (doc/reference/10-external-simulator.md).
//!
//! The other simulator may list the runs first (@c runs), then asks for the
//! next run, or for the run of an index (@c next): RobotIK answers its case,
//! its seed and the values of its inputs, so that the other simulator
//! prepares its world for them, then plays it with @c reset, @c step and
//! @c conclude (@ref ExternalSession). The next @c next, a @c quit or the end
//! of the connection records the run.
//!
//! @par Contract
//! - Promises: one JSON-RPC 2.0 answer for each request with an @c id but
//!   @c quit; each run opened is
//!   recorded, in the order played: played, or not opened (its error); a
//!   run asked for again by its index is recorded again. At the end, every
//!   run never opened is recorded as not played (an error too), unless the
//!   other simulator asked for a run by its index: it chose its runs then.
//! - Expects: scenarios with @c physics: { backend: external }; one thread.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Simulation/Package/ExternalSession.hpp"
#include "RobotIK/Simulation/Package/RunReport.hpp"
#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A run to play: what the other simulator needs to prepare its world, and
//! how to open it.
// ****************************************************************************
struct ExternalRun
{
    //! Id of the case in the experiment, @c default for a scenario.
    std::string case_id;
    //! Name of the scenario, for the record of a run that does not open.
    std::string scenario;
    //! Seed of the run; none: the seed of the scenario.
    std::optional<std::uint64_t> seed;
    //! Values of inputs the run gives, by name, as text; the others take
    //! their default.
    std::map<std::string, std::string, std::less<>> inputs;
    //! Opens the simulation of the run.
    std::function<Result<StandaloneSimulation>()> open;
};

// ****************************************************************************
//! The runs played with another simulator, and their records.
//!
//! Why: an experiment has several runs (cases times seeds). The other
//! simulator must prepare its world for each one, so it asks for the runs
//! one after the other on the same connection instead of starting RobotIK
//! again for each run.
//!
//! How: @ref handle answers @c runs (the list) and @c next (open the next
//! run, or the run of an index) itself, and passes @c reset, @c step and
//! @c conclude to the @ref ExternalSession of the run in progress. Each run
//! is recorded when the next one starts, at @c quit or at @ref finish.
//!
//! From tests/Scenario/TestExternalRuns.cpp:
//! @code
//! robotik::ExternalRuns runs({ front, back }, { "time" });
//! // The other simulator asks for the first run: case, seed and inputs.
//! std::string answer = runs.handle(R"({"jsonrpc": "2.0", "id": 1, "method": "next"})");
//! answer = runs.handle(R"({"jsonrpc": "2.0", "id": 2, "method": "reset"})");
//! // ... steps of the run, then the next run records the first one.
//! answer = runs.handle(R"({"jsonrpc": "2.0", "id": 3, "method": "next"})");
//! // runs.records()[0] is the record of the first run.
//! @endcode
// ****************************************************************************
class ExternalRuns
{
public:

    //! Called when a run is recorded, with its simulation (null when it
    //! could not be opened): a host prints it.
    using Recorded =
        std::function<void(RunRecord const&, Simulation const* p_simulation)>;

    // -------------------------------------------------------------------------
    //! @param p_runs The runs, in the order they are played.
    //! @param p_metrics Names or queries measured in each record.
    //! @param p_recorded Called for each record; may be empty.
    // -------------------------------------------------------------------------
    ExternalRuns(std::vector<ExternalRun> p_runs,
                 std::vector<std::string> p_metrics,
                 Recorded p_recorded = {});
    ~ExternalRuns();
    ExternalRuns(ExternalRuns const&) = delete;
    ExternalRuns& operator=(ExternalRuns const&) = delete;

    // -------------------------------------------------------------------------
    //! Plays one message. @c runs lists the runs without opening any;
    //! @c next records the run in progress and opens the next one, or the
    //! one of its @c index; a @c reset, @c step or @c conclude before the
    //! first @c next plays the first run.
    //! @return The answer line; empty after a @c quit.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string handle(std::string const& p_line);

    // -------------------------------------------------------------------------
    //! Records the run in progress, as a @c quit does: the other simulator
    //! left.
    // -------------------------------------------------------------------------
    void finish();

    //! @return False after a @c quit or @ref finish.
    [[nodiscard]] bool running() const
    {
        return m_running;
    }

    //! @return The record of each run, in order.
    [[nodiscard]] std::vector<RunRecord> const& records() const
    {
        return m_records;
    }

private:

    //! Opens the next run that opens; false when none is left.
    bool openNext();
    //! Opens the run of @p p_index, which becomes the last opened.
    //! @return Its error when it does not open (recorded).
    Result<void> open(std::size_t p_index);
    //! The answer to @c next for the run of @p p_index, just opened.
    std::string announce(std::size_t p_index) const;
    //! The answer to @c runs.
    std::string list() const;
    //! Records the run in progress, if any.
    void record();
    //! Keeps a record and tells the host.
    void keep(RunRecord p_record, Simulation const* p_simulation);
    std::vector<ExternalRun> m_runs;
    std::vector<std::string> m_metrics;
    Recorded m_recorded;
    std::vector<RunRecord> m_records;
    //! Index of the next run to open without an index.
    std::size_t m_next = 0U;
    //! Index of the run in progress.
    std::size_t m_current = 0U;
    //! Whether each run was opened once, played or not.
    std::vector<bool> m_opened_once;
    //! The other simulator asked for a run by its index.
    bool m_chosen = false;
    //! The run in progress: its simulation, then the session that plays it
    //! (destroyed first).
    std::optional<StandaloneSimulation> m_opened;
    std::unique_ptr<ExternalSession> m_session;
    bool m_running = true;
};

// ----------------------------------------------------------------------------
//! A run opened on @p p_simulation, as a JSON object: its rank, its case,
//! the id of its scenario, its seed and the value of each input.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string describeRun(Simulation const& p_simulation,
                                      std::string const& p_case,
                                      std::size_t p_index,
                                      std::size_t p_count);

// ----------------------------------------------------------------------------
//! The answer to @c next for a run opened on @p p_simulation
//! (@ref describeRun).
// ----------------------------------------------------------------------------
[[nodiscard]] std::string announceRun(Simulation const& p_simulation,
                                      std::string const& p_case,
                                      std::size_t p_index,
                                      std::size_t p_count);

} // namespace robotik
