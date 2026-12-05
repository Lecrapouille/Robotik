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
//! A declared name, independent of any actor id or visual track name.
static robotik::ConfigNode agenda()
{
    return robotik::require(robotik::ConfigNode::parse(R"(
appointments:
  - { id: a, visitor: Alice Dupont, host: Ms Martin, time: "10:00", room: A }
)"));
}

//! The hour of the meeting.
static robotik::Seconds const TEN{ 36000.0 };

//! What Alice tells the robot.
static VisitorRegister::Request const ALICE{ "Alice Dupont",
                                             "Ms Martin",
                                             "10:00" };

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RecordsTheMatchedAppointmentOnce)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    auto const reply = visitors.checkIn(ALICE, 2.0_s, TEN);
    EXPECT_EQ(reply.outcome, VisitorRegister::Outcome::Registered);
    EXPECT_EQ(reply.appointment.id, "a");
    EXPECT_EQ(reply.appointment.visitor, "Alice Dupont");
    EXPECT_EQ(reply.appointment.room, "A");
    EXPECT_EQ(visitors.countArrivals(), 1U);
    EXPECT_EQ(visitors.checkIn(ALICE, 3.0_s, TEN).outcome,
              VisitorRegister::Outcome::AlreadyRegistered);
    EXPECT_EQ(visitors.countArrivals(), 1U);
    visitors.reset();
    EXPECT_EQ(visitors.countArrivals(), 0U);
    EXPECT_EQ(visitors.checkIn(ALICE, 4.0_s, TEN).outcome,
              VisitorRegister::Outcome::Registered);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, AcceptsAnEmptyAgenda)
{
    auto config = agenda();
    config.put("appointments",
               robotik::require(robotik::ConfigNode::parse("[]")));
    VisitorRegister visitors;
    robotik::require(visitors.configure(config));
    EXPECT_EQ(visitors.checkIn(ALICE, 2.0_s, TEN).outcome,
              VisitorRegister::Outcome::NotFound);
    EXPECT_EQ(visitors.countArrivals(), 0U);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RequiresTheNameHostAndTimeToMatch)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    for (VisitorRegister::Request const& request :
         { VisitorRegister::Request{ "Bob", "Ms Martin", "10:00" },
           VisitorRegister::Request{ "Alice Dupont", "Ms Durand", "10:00" },
           VisitorRegister::Request{ "Alice Dupont", "Ms Martin", "11:00" } })
    {
        SCOPED_TRACE(request.visitor + ", " + request.host + ", " +
                     request.time);
        EXPECT_EQ(visitors.checkIn(request, 2.0_s, TEN).outcome,
                  VisitorRegister::Outcome::NotFound);
        EXPECT_EQ(visitors.countArrivals(), 0U);
    }
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, ComparesTheHourWithTheMeeting)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    auto const late =
        visitors.checkIn(ALICE, 2.0_s, TEN + robotik::Seconds(901.0));
    EXPECT_EQ(late.outcome, VisitorRegister::Outcome::TooLate);
    EXPECT_EQ(late.appointment.host, "Ms Martin");
    EXPECT_EQ(visitors.countArrivals(), 0U);
    auto const early =
        visitors.checkIn(ALICE, 3.0_s, TEN - robotik::Seconds(1200.0));
    EXPECT_EQ(early.outcome, VisitorRegister::Outcome::Registered);
    EXPECT_DOUBLE_EQ(early.before.value(), 1200.0);
    auto config = agenda();
    config.put("late_after", robotik::ConfigNode("1000"));
    robotik::require(visitors.configure(config));
    EXPECT_EQ(
        visitors.checkIn(ALICE, 2.0_s, TEN + robotik::Seconds(901.0)).outcome,
        VisitorRegister::Outcome::Registered);
    robotik::require(
        config.set("appointments.0.time", robotik::ConfigNode("ten")));
    EXPECT_FALSE(visitors.configure(config)) << "the time must be an hour";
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
    EXPECT_EQ(visitors.checkIn(ALICE, 2.0_s, TEN).outcome,
              VisitorRegister::Outcome::Ambiguous);
    EXPECT_EQ(visitors.countArrivals(), 0U);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RejectsMalformedConfigurationWithoutReplacingTheAgenda)
{
    VisitorRegister visitors;
    robotik::require(visitors.configure(agenda()));
    for (std::string const text : { "[]",
                                    "{appointments: wrong}",
                                    "{appointments: [], typo: true}",
                                    "{appointments: [], requests: []}",
                                    "{appointments: [wrong]}",
                                    "{appointments: [{id: a}]}" })
    {
        SCOPED_TRACE(text);
        EXPECT_FALSE(visitors.configure(
            robotik::require(robotik::ConfigNode::parse(text))));
    }
    EXPECT_EQ(visitors.checkIn(ALICE, 2.0_s, TEN).outcome,
              VisitorRegister::Outcome::Registered);
}

// -----------------------------------------------------------------------------
TEST(ReceptionRegister, RejectsDuplicateIds)
{
    auto config = agenda();
    auto items = config.at("appointments");
    items.push(items.items().front());
    config.put("appointments", items);
    VisitorRegister visitors;
    EXPECT_FALSE(visitors.configure(config));
}

} // namespace
