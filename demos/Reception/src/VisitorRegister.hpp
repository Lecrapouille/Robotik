// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file VisitorRegister.hpp
/// The reception agenda and the arrivals recorded during one run.
///
/// @par Contract
/// Configuration errors return a Result. Only a unique appointment can
/// record an arrival. reset() clears arrivals and keeps the agenda.
#pragma once

#include "RobotIK/Common/Config.hpp"

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace reception
{

// ****************************************************************************
/// Checks a declared name, host and time against the local agenda.
/// Scripted requests map exact microphone text to those fields. This keeps
/// the demo repeatable before a dialogue interpreter supplies the fields.
/// Times such as "10:00" are agenda labels, not mission clock values.
/// Arrivals live in memory for one run; they do not notify the host.
///
/// @code
/// reception::VisitorRegister visitors;
/// robotik::require(visitors.configure(parameters.at("reception")));
/// auto reply = visitors.checkIn(sentence.text, context.time);
/// @endcode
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

    enum class Outcome
    {
        Registered,
        AlreadyRegistered,
        NotFound,
        Ambiguous,
        Unrecognized
    };

    struct Reply
    {
        Outcome outcome = Outcome::Unrecognized;
        /// Present for a unique match; a copy survives configure() and reset().
        Appointment appointment;
    };

    /// Validates appointments and scripted requests; failure keeps the old data.
    [[nodiscard]] robotik::Result<void>
    configure(robotik::ConfigNode const& p_node);

    /// Records at most one arrival per appointment, even across repeated requests.
    [[nodiscard]] Reply checkIn(std::string_view p_text,
                                robotik::Seconds p_now);

    /// Starts another run with the same agenda and no arrivals.
    void reset();

    /// Number of distinct appointments whose visitors have arrived.
    [[nodiscard]] std::size_t countArrivals() const;

private:

    struct Request
    {
        std::string text;
        std::string visitor;
        std::string host;
        std::string time;
    };

    std::vector<Appointment> m_appointments;
    std::vector<Request> m_requests;
    std::map<std::string, robotik::Seconds> m_arrivals;
};

} // namespace reception
