// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "VisitorRegister.hpp"

#include "RobotIK/Hal/Clock.hpp"

#include <algorithm>
#include <set>

namespace reception
{

// -----------------------------------------------------------------------------
//! Refuses empty or non-text fields instead of treating them as defaults.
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
    ROBOTIK_TRY(
        p_node.checkKeys({ "appointments", "late_after" }, "reception"));
    robotik::Seconds late_after{ 0.0 };
    ROBOTIK_TRY_ASSIGN(late_after,
                       p_node.quantity("late_after", robotik::Seconds(900.0)));
    // ConfigNode represents an empty YAML sequence as a null node.
    auto const& appointments_node = p_node.at("appointments");
    if (!appointments_node.isNull() && !appointments_node.isSequence())
    {
        return robotik::failure("reception: appointments must be a sequence");
    }
    std::vector<Appointment> appointments;
    std::set<std::string> ids;
    for (auto const& node : p_node.at("appointments").items())
    {
        ROBOTIK_TRY(node.checkKeys({ "id", "visitor", "host", "time", "room" },
                                   "reception appointment"));
        Appointment appointment;
        ROBOTIK_TRY_ASSIGN(appointment.id, readText(node, "id"));
        ROBOTIK_TRY_ASSIGN(appointment.visitor, readText(node, "visitor"));
        ROBOTIK_TRY_ASSIGN(appointment.host, readText(node, "host"));
        ROBOTIK_TRY_ASSIGN(appointment.time, readText(node, "time"));
        if (robotik::Result<robotik::Seconds> const hour =
                robotik::parseTimeOfDay(appointment.time);
            !hour)
        {
            return robotik::failure("reception appointment '" + appointment.id +
                                    "': " + hour.error());
        }
        ROBOTIK_TRY_ASSIGN(appointment.room, readText(node, "room"));
        if (!ids.insert(appointment.id).second)
        {
            return robotik::failure("reception: duplicate appointment id '" +
                                    appointment.id + "'");
        }
        appointments.push_back(std::move(appointment));
    }
    m_appointments = std::move(appointments);
    m_late_after = late_after;
    reset();
    return robotik::success();
}

// -----------------------------------------------------------------------------
VisitorRegister::Reply VisitorRegister::checkIn(Request const& p_request,
                                                robotik::Seconds p_now,
                                                robotik::Seconds p_hour)
{
    Appointment const* match = nullptr;
    for (Appointment const& appointment : m_appointments)
    {
        if (appointment.visitor != p_request.visitor ||
            appointment.host != p_request.host ||
            (!p_request.time.empty() && appointment.time != p_request.time))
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
    robotik::Seconds const before =
        robotik::parseTimeOfDay(match->time).value() - p_hour;
    if (before < robotik::Seconds(0.0) - m_late_after)
    {
        return { Outcome::TooLate, *match, before };
    }
    bool const inserted = m_arrivals.emplace(match->id, p_now).second;
    return { inserted ? Outcome::Registered : Outcome::AlreadyRegistered,
             *match,
             before };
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
