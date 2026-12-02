// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "VisitorRegister.hpp"

#include <gtest/gtest.h>

namespace
{

using reception::VisitorRegister;
using namespace robotik::literals;

// -----------------------------------------------------------------------------
/// A declared name, independent of any actor id or visual track name.
static robotik::ConfigNode agenda()
{
    return robotik::require(robotik::ConfigNode::parse(R"(
appointments:
  - { id: a, visitor: Alice Dupont, host: Ms Martin, time: "10:00", room: A }
requests:
  - { text: "My name is Alice.", visitor: Alice Dupont, host: Ms Martin, time: "10:00" }
)"));
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RecordsTheMatchedAppointmentOnce)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    auto const reply = visitors.checkIn("My name is Alice.", 2.0_s);
    EXPECT_EQ(reply.outcome, VisitorRegister::Outcome::Registered);
    EXPECT_EQ(reply.appointment.id, "a");
    EXPECT_EQ(reply.appointment.visitor, "Alice Dupont");
    EXPECT_EQ(reply.appointment.room, "A");
    EXPECT_EQ(visitors.countArrivals(), 1U);
    EXPECT_EQ(visitors.checkIn("My name is Alice.", 3.0_s).outcome,
              VisitorRegister::Outcome::AlreadyRegistered);
    EXPECT_EQ(visitors.countArrivals(), 1U);
    visitors.reset();
    EXPECT_EQ(visitors.countArrivals(), 0U);
    EXPECT_EQ(visitors.checkIn("My name is Alice.", 4.0_s).outcome,
              VisitorRegister::Outcome::Registered);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RefusesUnknownText)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    EXPECT_EQ(visitors.checkIn("Something else", 2.0_s).outcome,
              VisitorRegister::Outcome::Unrecognized);
    EXPECT_EQ(visitors.countArrivals(), 0U);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, AcceptsAnEmptyAgenda)
{
    auto config = agenda();
    config.put("appointments",
               robotik::require(robotik::ConfigNode::parse("[]")));
    VisitorRegister visitors;
    robotik::require(visitors.configure(config));
    EXPECT_EQ(visitors.checkIn("My name is Alice.", 2.0_s).outcome,
              VisitorRegister::Outcome::NotFound);
    EXPECT_EQ(visitors.countArrivals(), 0U);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RequiresTheNameHostAndTimeToMatch)
{
    for (auto const& [key, value] :
         std::vector<std::pair<std::string, std::string>>{
             { "visitor", "Bob" },
             { "host", "Ms Durand" },
             { "time", "11:00" } })
    {
        SCOPED_TRACE(key);
        auto config = agenda();
        robotik::require(
            config.set("requests.0." + key, robotik::ConfigNode(value)));
        VisitorRegister visitors;
        robotik::require(visitors.configure(config));
        EXPECT_EQ(visitors.checkIn("My name is Alice.", 2.0_s).outcome,
                  VisitorRegister::Outcome::NotFound);
        EXPECT_EQ(visitors.countArrivals(), 0U);
    }
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RefusesAmbiguousAppointments)
{
    auto config = agenda();
    auto appointments = config.at("appointments");
    auto other = appointments.items().front();
    other.put("id", robotik::ConfigNode("b"));
    other.put("room", robotik::ConfigNode("B"));
    appointments.push(other);
    config.put("appointments", appointments);
    VisitorRegister visitors;
    robotik::require(visitors.configure(config));
    EXPECT_EQ(visitors.checkIn("My name is Alice.", 2.0_s).outcome,
              VisitorRegister::Outcome::Ambiguous);
    EXPECT_EQ(visitors.countArrivals(), 0U);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RejectsMalformedConfigurationWithoutReplacingTheAgenda)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    for (std::string const text :
         { "[]",
           "{appointments: wrong, requests: []}",
           "{appointments: [], requests: [], typo: true}",
           "{appointments: [wrong], requests: []}",
           "{appointments: [{id: a}], requests: []}",
           "{appointments: [], requests: [{text: [wrong]}]}" })
    {
        SCOPED_TRACE(text);
        EXPECT_FALSE(visitors.configure(
            robotik::require(robotik::ConfigNode::parse(text))));
    }
    EXPECT_EQ(visitors.checkIn("My name is Alice.", 2.0_s).outcome,
              VisitorRegister::Outcome::Registered);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RejectsDuplicateIdsAndScriptedRequests)
{
    for (std::string const key : { "appointments", "requests" })
    {
        SCOPED_TRACE(key);
        auto config = agenda();
        auto items = config.at(key);
        items.push(items.items().front());
        config.put(key, items);
        VisitorRegister visitors;
        EXPECT_FALSE(visitors.configure(config));
    }
}

} // namespace
