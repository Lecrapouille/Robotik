// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/ExternalRuns.hpp"

#include "RobotIK/Simulation/Assets/Config.hpp"

#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace robotik
{

// ----------------------------------------------------------------------------
//! A string as a JSON string, quotes included.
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
//! The values of inputs as a JSON object.
static std::string
inputsObject(std::map<std::string, std::string, std::less<>> const& p_inputs)
{
    std::string out = "{";
    char const* comma = "";
    for (auto const& [name, value] : p_inputs)
    {
        out += comma + quoted(name) + ": " + quoted(value);
        comma = ", ";
    }
    return out + "}";
}

// ----------------------------------------------------------------------------
//! The record of a run that was not played.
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
      m_recorded(std::move(p_recorded)),
      m_opened_once(m_runs.size(), false)
{
}

// -----------------------------------------------------------------------------
ExternalRuns::~ExternalRuns() = default;

// -----------------------------------------------------------------------------
std::string ExternalRuns::handle(std::string const& p_line)
{
    Result<ConfigNode> const parsed = ConfigNode::parse(p_line);
    bool const request = parsed && parsed.value().isMap() &&
                         parsed.value().text("jsonrpc") == "2.0";
    std::string const method =
        request ? parsed.value().text("method") : std::string();
    // A request without id is a notification: it gets no answer.
    bool const notification = request && !parsed.value().has("id");
    std::string const id = request ? jsonRpcId(parsed.value()) : "null";
    auto const answer = [&](std::string const& p_result)
    { return notification ? std::string() : jsonRpcResult(id, p_result); };
    auto const refuse = [&](int p_code, std::string const& p_error)
    {
        return notification ? std::string()
                            : jsonRpcError(id, p_code, p_error);
    };
    if (method == "runs")
    {
        return answer(list());
    }
    if (method == "next")
    {
        record();
        ConfigNode const& params = parsed.value().at("params");
        if (!params.isMap() || !params.has("index"))
        {
            return answer(openNext() ? announce(m_current)
                                     : std::string("{\"run\": null}"));
        }
        Result<std::uint32_t> const index = params.count("index", 0U);
        if (!index)
        {
            return refuse(ExternalSession::INVALID_PARAMS, index.error());
        }
        m_chosen = true;
        if (index.value() >= m_runs.size())
        {
            return refuse(ExternalSession::INVALID_PARAMS,
                          "no run of index " + std::to_string(index.value()) +
                              ": there are " + std::to_string(m_runs.size()) +
                              " runs");
        }
        if (Result<void> const opened = open(index.value()); !opened)
        {
            return refuse(ExternalSession::INVALID_PARAMS, opened.error());
        }
        return answer(announce(m_current));
    }
    if (method == "quit")
    {
        finish();
        return {};
    }
    if (m_session == nullptr && m_next == 0U)
    {
        openNext(); // a client that never asks for a run plays the first one
    }
    if (m_session == nullptr)
    {
        return refuse(ExternalSession::INVALID_REQUEST, "no run left to play");
    }
    return m_session->handle(p_line);
}

// -----------------------------------------------------------------------------
void ExternalRuns::finish()
{
    record();
    for (std::size_t i = 0U; i < m_runs.size() && !m_chosen; ++i)
    {
        if (!m_opened_once[i])
        {
            m_opened_once[i] = true;
            keep(unplayed(m_runs[i],
                          "not played: the other simulator left first"),
                 nullptr);
        }
    }
    m_running = false;
}

// -----------------------------------------------------------------------------
bool ExternalRuns::openNext()
{
    while (m_next < m_runs.size())
    {
        if (open(m_next))
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
Result<void> ExternalRuns::open(std::size_t p_index)
{
    ExternalRun const& run = m_runs[p_index];
    m_next = p_index + 1U;
    m_opened_once[p_index] = true;
    Result<StandaloneSimulation> opened = run.open();
    if (!opened)
    {
        keep(unplayed(run, opened.error()), nullptr);
        return failure(opened.error());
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
            simulation, [this](Seconds p_dt) { m_opened->step(p_dt); });
    }
    catch (std::invalid_argument const& p_error)
    {
        m_opened.reset();
        keep(unplayed(run, p_error.what()), nullptr);
        return failure(p_error.what());
    }
    m_current = p_index;
    return success();
}

// -----------------------------------------------------------------------------
std::string ExternalRuns::announce(std::size_t p_index) const
{
    return announceRun(m_opened->simulation(),
                       m_runs[p_index].case_id,
                       p_index,
                       m_runs.size());
}

// -----------------------------------------------------------------------------
std::string ExternalRuns::list() const
{
    std::ostringstream out;
    out << "{\"runs\": [";
    for (std::size_t i = 0U; i < m_runs.size(); ++i)
    {
        ExternalRun const& run = m_runs[i];
        out << (i == 0U ? "" : ", ") << "{\"index\": " << i
            << ", \"count\": " << m_runs.size()
            << ", \"case\": " << quoted(run.case_id)
            << ", \"scenario\": " << quoted(run.scenario) << ", \"seed\": ";
        if (run.seed)
        {
            out << *run.seed;
        }
        else
        {
            out << "null";
        }
        out << ", \"inputs\": " << inputsObject(run.inputs) << '}';
    }
    out << "]}";
    return out.str();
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
    keep(captureRun(simulation, m_runs[m_current].case_id, m_metrics),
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
std::string describeRun(Simulation const& p_simulation,
                        std::string const& p_case,
                        std::size_t p_index,
                        std::size_t p_count)
{
    std::ostringstream out;
    out << "{\"index\": " << p_index << ", \"count\": " << p_count
        << ", \"case\": " << quoted(p_case) << ", \"scenario\": "
        << quoted(p_simulation.scenario().mission.id)
        << ", \"seed\": " << p_simulation.seed().value << ", \"inputs\": {";
    char const* comma = "";
    for (auto const& [name, value] : p_simulation.scenario().mission.inputs)
    {
        out << comma << quoted(name) << ": " << quoted(value.text);
        comma = ", ";
    }
    out << "}}";
    return out.str();
}

// -----------------------------------------------------------------------------
std::string announceRun(Simulation const& p_simulation,
                        std::string const& p_case,
                        std::size_t p_index,
                        std::size_t p_count)
{
    return "{\"run\": " +
           describeRun(p_simulation, p_case, p_index, p_count) + "}";
}

} // namespace robotik
