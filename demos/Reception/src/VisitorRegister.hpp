// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file VisitorRegister.hpp
//! The reception agenda and the arrivals recorded during one run.
//!
//! @par Contract
//! Configuration errors return a Result. Only a unique appointment can
//! record an arrival. reset() clears arrivals and keeps the agenda.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace reception
{

// ****************************************************************************
//! Checks a declared name, host and time against the local agenda.
//! The fields come from what the visitor told (the slots @c name, @c host
//! and @c time of the sentences the microphone heard); the register does
//! not read words. The time of an appointment ("10:00") is compared with
//! the hour of the clock of the mission (@c RobotContext::time_of_day): a
//! visitor later than @c late_after (15 min by default) is not
//! registered. Arrivals live in memory for one run; they do not notify the
//! host.
//!
//! @code
//! reception::VisitorRegister visitors;
//! robotik::require(visitors.configure(parameters.at("reception")));
//! auto reply = visitors.checkIn({ "Alice Dupont", "Ms Martin", "10:00" },
//!                               context.time, context.time_of_day);
//! @endcode
// ****************************************************************************
class VisitorRegister
{
public:

    struct Appointment
    {
        std::string id;
        std::string visitor;
        std::string host;
        std::string time;
        std::string room;
    };

    //! What the visitor declared.
    struct Request
    {
        std::string visitor;
        std::string host;
        //! "10:00"; empty: the visitor does not know, the agenda says it.
        std::string time;
    };

    enum class Outcome
    {
        Registered,
        AlreadyRegistered,
        NotFound,
        Ambiguous,
        TooLate
    };

    struct Reply
    {
        Outcome outcome = Outcome::NotFound;
        //! Present for a unique match; a copy survives configure() and reset().
        Appointment appointment;
        //! Time from now to the meeting: positive when the visitor is
        //! early, negative when late.
        robotik::Seconds before{ 0.0 };
    };

    //! Validates the appointments; failure keeps the old data.
    [[nodiscard]] robotik::Result<void>
    configure(robotik::ConfigNode const& p_node);

    //! Records at most one arrival per appointment, even across repeated
    //! requests, unless the visitor is too late.
    //! @param p_request What the visitor declared.
    //! @param p_now Clock of the mission, kept as the arrival time.
    //! @param p_hour The hour now, compared with the time of the meeting.
    [[nodiscard]] Reply checkIn(Request const& p_request,
                                robotik::Seconds p_now,
                                robotik::Seconds p_hour);

    //! Starts another run with the same agenda and no arrivals.
    void reset();

    //! Number of distinct appointments whose visitors have arrived.
    [[nodiscard]] std::size_t countArrivals() const;

private:

    std::vector<Appointment> m_appointments;
    //! A visitor later than this is not registered.
    robotik::Seconds m_late_after{ 900.0 };
    std::map<std::string, robotik::Seconds> m_arrivals;
};

} // namespace reception
