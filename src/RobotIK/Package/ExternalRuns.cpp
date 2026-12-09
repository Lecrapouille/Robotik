// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Package/ExternalRuns.hpp"

#include "RobotIK/Common/Config.hpp"

#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace robotik
{

// ----------------------------------------------------------------------------
/// A string as a JSON string, quotes included.
static std::string quoted(std::string const& p_text)
{
    std::string out = "\"";
    for (char const c : p_text)
    {
        if (c == '"' || c == '\\')
        {
            out += '\\';
            out += c;
        }
        else if (static_cast<unsigned char>(c) < 0x20U)
        {
            char escaped[8];
            std::snprintf(escaped,
                          sizeof(escaped),
                          "\\u%04x",
                          static_cast<unsigned>(c));
            out += escaped;
        }
        else
        {
            out += c;
        }
    }
    return out + "\"";
}

// ----------------------------------------------------------------------------
/// The record of a run that was not played.
static RunRecord unplayed(ExternalRun const& p_run, std::string p_error)
{
    RunRecord record;
    record.case_id = p_run.case_id;
    record.scenario = p_run.scenario;
    record.seed = p_run.seed.value_or(0U);
    record.error = std::move(p_error);
    return record;
}

// -----------------------------------------------------------------------------
ExternalRuns::ExternalRuns(std::vector<ExternalRun> p_runs,
                           std::vector<std::string> p_metrics,
                           Recorded p_recorded)
    : m_runs(std::move(p_runs)),
      m_metrics(std::move(p_metrics)),
      m_recorded(std::move(p_recorded))
{
}

// -----------------------------------------------------------------------------
ExternalRuns::~ExternalRuns() = default;

// -----------------------------------------------------------------------------
std::string ExternalRuns::handle(std::string const& p_line)
{
    Result<ConfigNode> const parsed = ConfigNode::parse(p_line);
    std::string const op = parsed && parsed.value().isMap()
                               ? parsed.value().text("op")
                               : std::string();
    if (op == "next")
    {
        record();
        return open() ? announceRun(m_opened->simulation(),
                                    m_runs[m_next - 1U].case_id,
                                    m_next - 1U,
                                    m_runs.size())
                      : std::string("{\"run\": null}");
    }
    if (op == "quit")
    {
        finish();
        return {};
    }
    if (m_session == nullptr && m_next == 0U)
    {
        open(); // a client that never asks for a run plays the first one
    }
    if (m_session == nullptr)
    {
        return "{\"error\": \"no run left to play\"}";
    }
    return m_session->handle(p_line);
}

// -----------------------------------------------------------------------------
void ExternalRuns::finish()
{
    record();
    for (; m_next < m_runs.size(); ++m_next)
    {
        keep(unplayed(m_runs[m_next],
                      "not played: the other simulator left first"),
             nullptr);
    }
    m_running = false;
}

// -----------------------------------------------------------------------------
bool ExternalRuns::open()
{
    while (m_next < m_runs.size())
    {
        ExternalRun const& run = m_runs[m_next++];
        Result<StandaloneSimulation> opened = run.open();
        if (!opened)
        {
            keep(unplayed(run, opened.error()), nullptr);
            continue;
        }
        m_opened.emplace(opened.take());
        Simulation& simulation = m_opened->simulation();
        if (run.seed)
        {
            simulation.reset(Seed{ *run.seed });
        }
        try
        {
            m_session = std::make_unique<ExternalSession>(
                simulation,
                [this](Seconds p_dt) { m_opened->step(p_dt); });
        }
        catch (std::invalid_argument const& p_error)
        {
            m_opened.reset();
            keep(unplayed(run, p_error.what()), nullptr);
            continue;
        }
        return true;
    }
    return false;
}

// -----------------------------------------------------------------------------
void ExternalRuns::record()
{
    if (m_session == nullptr)
    {
        return;
    }
    m_session.reset();
    Simulation& simulation = m_opened->simulation();
    simulation.conclude();
    keep(captureRun(simulation, m_runs[m_next - 1U].case_id, m_metrics),
         &simulation);
    m_opened.reset();
}

// -----------------------------------------------------------------------------
void ExternalRuns::keep(RunRecord p_record, Simulation const* p_simulation)
{
    m_records.push_back(std::move(p_record));
    if (m_recorded)
    {
        m_recorded(m_records.back(), p_simulation);
    }
}

// -----------------------------------------------------------------------------
std::string announceRun(Simulation const& p_simulation,
                        std::string const& p_case,
                        std::size_t p_index,
                        std::size_t p_count)
{
    std::ostringstream out;
    out << "{\"run\": {\"index\": " << p_index << ", \"count\": " << p_count
        << ", \"case\": " << quoted(p_case) << ", \"scenario\": "
        << quoted(p_simulation.scenario().mission.id)
        << ", \"seed\": " << p_simulation.seed().value << ", \"inputs\": {";
    char const* comma = "";
    for (auto const& [name, value] : p_simulation.scenario().mission.inputs)
    {
        out << comma << quoted(name) << ": " << quoted(value.text);
        comma = ", ";
    }
    out << "}}}";
    return out.str();
}

} // namespace robotik
