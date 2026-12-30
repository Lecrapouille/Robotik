// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// Two visitors at the desk: the answer goes to the one who asked, whoever the
// robot looks at when it speaks.

#include "RobotIK/Mission/Run.hpp"
#include "main.hpp"

#include "ReceptionSkills.hpp"
#include "VisitorRegister.hpp"

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <deque>
#include <map>
#include <string>
#include <vector>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
TEST(CheckIn, AnswersThePersonWhoAskedNotTheOneItLooksAt)
{
    robotik::RoboticCell team;
    robotik::RobotRuntime& robot = team.addRobot(
        "desk", repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto& voice = robot.addActuator<robotik::Speaker>("voice");
    robotik::MissionSpec spec;
    spec.id = "desk";
    spec.start_of_day = robotik::Seconds(36000.0);
    robotik::require(team.activate());
    robotik::Mission mission(team, spec);
    reception::VisitorRegister visitors;
    robotik::require(
        visitors.configure(robotik::require(robotik::ConfigNode::parse(R"yaml(
appointments:
  - { id: a, visitor: Alice Dupont, host: Ms Martin, time: "10:00", room: A }
  - { id: b, visitor: Bob Petit, host: Mr Roux, time: "10:00", room: B }
)yaml"))));
    reception::Attention attention;
    std::deque<reception::CheckInSkill::Said> said;
    robotik::SkillId const check_in =
        mission.skills().add<reception::CheckInSkill>(
            { .name = "CheckIn",
              .resources = { team.resources().require("voice") } },
            &voice,
            nullptr,
            attention,
            visitors,
            nullptr,
            &said);
    mission.start();

    // Alice and Bob both gave their details; Bob is in front of the robot.
    said.push_back({ "alice", { "Alice Dupont", "Ms Martin", "10:00" } });
    said.push_back({ "bob", { "Bob Petit", "Mr Roux", "10:00" } });
    attention.person = "bob";
    std::map<std::string, std::string> rooms;
    for (int visitor = 0; visitor < 2; ++visitor)
    {
        (void)mission.skills().request(check_in);
        for (int i = 0; i < 1500; ++i)
        {
            robotik::stepMission(mission, 0.01_s);
            for (robotik::Speaker::Sentence const& words : voice.takeSaid())
            {
                rooms[words.to] =
                    words.tells.empty() ? words.id : words.tells.at("room");
            }
        }
        // The robot turns to the other one meanwhile.
        attention.person = "alice";
    }
    EXPECT_EQ(rooms,
              (std::map<std::string, std::string>{ { "alice", "A" },
                                                   { "bob", "B" } }));
    robotik::Beliefs const& beliefs = mission.beliefs();
    EXPECT_EQ(beliefs.recall("registered_alice"), 1.0);
    EXPECT_EQ(beliefs.recall("registered_bob"), 1.0);
    EXPECT_EQ(beliefs.recall("answered_alice"), 1.0);
    EXPECT_EQ(visitors.countArrivals(), 2U);
    EXPECT_TRUE(said.empty());
}

// -----------------------------------------------------------------------------
TEST(CheckIn, AcceptsACorrectionOnlyFromTheVisitorAddressingThisDesk)
{
    robotik::RoboticCell team;
    auto& robot = team.addRobot(
        "desk", repoFile("tests/data/robots/simple_revolute_robot.urdf"));
    auto& voice = robot.addActuator<robotik::Speaker>("voice");
    robotik::Microphone ear("ear", {});
    reception::Attention attention;
    reception::VisitorRegister visitors;
    robotik::require(
        visitors.configure(robotik::require(robotik::ConfigNode::parse(R"yaml(
appointments:
  - { id: a, visitor: Alice Dupont, host: Ms Martin, time: "10:00", room: A }
)yaml"))));
    robotik::MissionSpec spec;
    spec.id = "desk";
    spec.start_of_day = robotik::Seconds(36000.0);
    robotik::require(team.activate());
    robotik::Mission mission(team, spec);
    auto const check_in = mission.skills().add<reception::CheckInSkill>(
        { .name = "CheckIn",
          .resources = { team.resources().require("voice") } },
        &voice, &ear, attention, visitors);
    mission.start();
    attention.person = "alice";

    // Alice corrects the host. A later conversation must not undo the correction.
    ear.hear({ .speaker = "alice", .to = robot.robot().id(),
               .tells = { { "name", "Alice Dupont" }, { "host", "Mr Roux" },
                          { "time", "10:00" } } });
    ear.hear({ .speaker = "alice", .to = robot.robot().id(),
               .tells = { { "host", "Ms Martin" } } });
    ear.hear({ .speaker = "bob", .to = robot.robot().id(),
               .tells = { { "host", "Mr Roux" } } });
    ear.hear({ .speaker = "alice", .to = "bob",
               .tells = { { "host", "Mr Roux" } } });

    (void)mission.skills().request(check_in);
    for (int i = 0; i < 100; ++i)
    {
        robotik::stepMission(mission, 0.01_s);
    }
    EXPECT_EQ(mission.beliefs().recall("registered_alice"), 1.0);
    EXPECT_EQ(visitors.countArrivals(), 1U);
}
