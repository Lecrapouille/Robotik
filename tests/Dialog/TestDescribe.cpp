// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// What the robot knows and does, in words (Autonomy/Dialog/Describe.hpp).

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Dialog/Describe.hpp"
#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"
#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"

#include <array>

// -----------------------------------------------------------------------------
TEST(Describe, BeliefsFactsAndWordsWithoutCoordinates)
{
    robotik::Beliefs beliefs;
    beliefs.add("red_cube", robotik::Vector3(0.40, 0.20, 0.02));
    beliefs.add("box", robotik::Vector3(0.40, -0.20, 0.04));
    ASSERT_TRUE(beliefs.observe("red_cube", robotik::Vector3(0.40, 0.20, 0.02),
                                0.9F, robotik::Seconds(1.0)));
    beliefs.observePerson("woman", robotik::Vector3(2.0, 0.0, 0.0), 0.8F,
                          robotik::Seconds(2.5));

    std::array<robotik::Robot const*, 1> const team{ nullptr };
    robotik::CellContext context{ beliefs };
    context.time = robotik::Seconds(3.0);
    context.time_of_day = robotik::Seconds(10.0 * 3600.0);
    context.team = team;

    std::string const text_domain =
        "(define (domain d) (:requirements :strips :typing)\n"
        "  (:types cube - object bin - object)\n"
        "  (:predicates\n"
        "    (seen ?o - object) ; observed by the camera\n"
        "    (in ?o - cube ?b - bin) ; resting inside the bin\n"
        "    (known ?o - object)) ; the robot knows where it is\n"
        "  (:derived (known ?o - object) (seen ?o))\n"
        "  (:action noop :parameters () :precondition () :effect ()))\n";
    robotik::DomainSchema const domain =
        robotik::require(robotik::parseDomain(text_domain));
    std::vector<std::pair<std::string, std::string>> const entities{
        { "red_cube", "cube" }, { "box", "bin" }
    };

    robotik::PlanningDomain planning;
    planning.observe("seen",
                     [](robotik::CellContext const& p_context, robotik::Args p_args)
                     {
                         robotik::WorldObject const* object =
                             p_context.beliefs.find(p_args[0]);
                         return robotik::truth(object != nullptr &&
                                               robotik::observed(*object));
                     });
    std::map<std::string, std::vector<std::string>, std::less<>> const words{
        { "red_cube", { "le cube rouge", "red cube" } }
    };

    std::vector<robotik::PlanningObject> const things{
        { "red_cube", "red_cube", "cube" }, { "box", "box", "bin" }
    };
    robotik::Knowledge const knowledge(planning, domain, things, {});
    robotik::DescribeInput const input{ .context = context,
                                        .entities = entities,
                                        .words = &words,
                                        .knowledge = &knowledge };
    std::string const text = robotik::describe(input);

    EXPECT_THAT(text, HasSubstr("Hour: 10:00"));
    EXPECT_THAT(text, HasSubstr("- red_cube (cube, called \"le cube rouge\" or "
                                "\"red cube\"): seen 2.0 s ago, 0.45 m away, to the left"));
    EXPECT_THAT(text, HasSubstr("- box (bin): not seen yet; expected 0.45 m away, "
                                "to the right"));
    EXPECT_THAT(text, HasSubstr("People:\n- woman: 2.00 m away, ahead"));
    EXPECT_THAT(text, HasSubstr("- (seen red_cube): observed by the camera\n"));
    EXPECT_THAT(text,
                HasSubstr("Facts:\n- (known red_cube): the robot knows where "
                          "it is\n"))
        << "a rule of the domain is a fact too";
    EXPECT_THAT(text, Not(HasSubstr("(seen box)")));
    EXPECT_THAT(text, Not(HasSubstr("Activity")));
    // The observed object comes first.
    EXPECT_LT(text.find("red_cube"), text.find("- box"));
    // The same input gives the same text.
    EXPECT_EQ(robotik::describe(input), text);
}

// -----------------------------------------------------------------------------
TEST(Describe, OnlyTheHourWhenNothingIsKnown)
{
    robotik::Beliefs beliefs;
    robotik::CellContext context{ beliefs };
    EXPECT_EQ(robotik::describe({ .context = context }),
              "Hour: 00:00 (0.0 s since the start).\n");
}
