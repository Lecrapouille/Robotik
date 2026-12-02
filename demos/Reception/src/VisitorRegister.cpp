// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "VisitorRegister.hpp"

#include <algorithm>
#include <set>

namespace reception
{

// -----------------------------------------------------------------------------
/// Refuses empty or non-text fields instead of treating them as defaults.
static robotik::Result<std::string> readText(robotik::ConfigNode const& p_node,
                                             std::string_view p_key)
{
    auto const& field = p_node.at(p_key);
    if (!field.isScalar() || field.scalar().empty())
    {
        return robotik::failure("reception: '" + std::string(p_key) +
                                "' must be non-empty text");
    }
    return field.scalar();
}

// -----------------------------------------------------------------------------
robotik::Result<void>
VisitorRegister::configure(robotik::ConfigNode const& p_node)
{
    if (!p_node.isMap())
    {
        return robotik::failure("reception: expected an agenda map");
    }
    ROBOTIK_TRY(p_node.checkKeys({ "appointments", "requests" }, "reception"));
    // ConfigNode represents an empty YAML sequence as a null node.
    auto const& appointments_node = p_node.at("appointments");
    auto const& requests_node = p_node.at("requests");
    if ((!appointments_node.isNull() && !appointments_node.isSequence()) ||
        (!requests_node.isNull() && !requests_node.isSequence()))
    {
        return robotik::failure(
            "reception: appointments and requests must be sequences");
    }
    std::vector<Appointment> appointments;
    std::vector<Request> requests;
    std::set<std::string> ids;
    std::set<std::string> texts;
    for (auto const& node : p_node.at("appointments").items())
    {
        ROBOTIK_TRY(node.checkKeys({ "id", "visitor", "host", "time", "room" },
                                   "reception appointment"));
        Appointment appointment;
        ROBOTIK_TRY_ASSIGN(appointment.id, readText(node, "id"));
        ROBOTIK_TRY_ASSIGN(appointment.visitor, readText(node, "visitor"));
        ROBOTIK_TRY_ASSIGN(appointment.host, readText(node, "host"));
        ROBOTIK_TRY_ASSIGN(appointment.time, readText(node, "time"));
        ROBOTIK_TRY_ASSIGN(appointment.room, readText(node, "room"));
        if (!ids.insert(appointment.id).second)
        {
            return robotik::failure("reception: duplicate appointment id '" +
                                    appointment.id + "'");
        }
        appointments.push_back(std::move(appointment));
    }
    for (auto const& node : p_node.at("requests").items())
    {
        ROBOTIK_TRY(node.checkKeys({ "text", "visitor", "host", "time" },
                                   "reception request"));
        Request request;
        ROBOTIK_TRY_ASSIGN(request.text, readText(node, "text"));
        ROBOTIK_TRY_ASSIGN(request.visitor, readText(node, "visitor"));
        ROBOTIK_TRY_ASSIGN(request.host, readText(node, "host"));
        ROBOTIK_TRY_ASSIGN(request.time, readText(node, "time"));
        if (!texts.insert(request.text).second)
        {
            return robotik::failure("reception: duplicate request text '" +
                                    request.text + "'");
        }
        requests.push_back(std::move(request));
    }
    m_appointments = std::move(appointments);
    m_requests = std::move(requests);
    reset();
    return robotik::success();
}

// -----------------------------------------------------------------------------
VisitorRegister::Reply VisitorRegister::checkIn(std::string_view p_text,
                                                robotik::Seconds p_now)
{
    auto const request = std::ranges::find(m_requests, p_text, &Request::text);
    if (request == m_requests.end())
    {
        return {};
    }
    Appointment const* match = nullptr;
    for (Appointment const& appointment : m_appointments)
    {
        if (appointment.visitor != request->visitor ||
            appointment.host != request->host ||
            appointment.time != request->time)
        {
            continue;
        }
        if (match != nullptr)
        {
            return { Outcome::Ambiguous, {} };
        }
        match = &appointment;
    }
    if (match == nullptr)
    {
        return { Outcome::NotFound, {} };
    }
    bool const inserted = m_arrivals.emplace(match->id, p_now).second;
    return { inserted ? Outcome::Registered : Outcome::AlreadyRegistered,
             *match };
}

// -----------------------------------------------------------------------------
void VisitorRegister::reset()
{
    m_arrivals.clear();
}

// -----------------------------------------------------------------------------
std::size_t VisitorRegister::countArrivals() const
{
    return m_arrivals.size();
}

} // namespace reception
