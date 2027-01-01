// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 17-PlanAndReplan.cpp
//! Change the observed departure point while a plan is pending.
//!
//! A tree says how to do the work. With a planner you say only what you want
//! (the goal), and the planner finds the actions. The possible actions are in a
//! PDDL file: for each one, its conditions and its effects. This lesson has one
//! action, `go`, and three places: a, b and c.
//!
//! The search takes time and the world can change meanwhile. The plan is then
//! wrong, and the mission must plan again.
// ****************************************************************************

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: a world reduced to one variable, the place of the robot. There
        // is no robot model and no physics. The empty cell only gives a clock.
        std::string place = "a";
        robotik::RoboticCell cell;
        robotik::MissionSpec spec;
        spec.knowledge.domain = "examples/walk.domain.pddl";
        // Pretend that the search takes 100 ms, to have time to change the world.
        spec.planner.latency = 0.1_s;
        robotik::require(cell.activate());

        // The last argument lists the objects of the world: a name and a type.
        robotik::Mission mission(cell, spec, { { "a", "place" },
                                              { "b", "place" },
                                              { "c", "place" } });

        // Step 2: connect the words of the PDDL file to the program.
        // `observe` tells if a fact is true now: (at a) is true when the robot is
        // at a. `bind` says which skill does an action: {1} is the second
        // argument of go, the destination ({0} is the departure).
        robotik::PlanningDomain& domain = mission.planning();
        domain.observe("at", [&place](robotik::CellContext const&, robotik::Args p_args)
                       { return p_args[0] == place; });
        domain.bind("go", { "Go({1})" });

        // One skill for every destination: ?to takes the name of the place.
        // `instantAction` makes a skill of a function that ends at once.
        mission.skills().add({ .name = "Go(?to)" },
                             robotik::instantAction([&place](robotik::Args p_args)
                             {
                                 place = p_args[0];
                                 return true;
                             }));

        // Step 3: ask to be at b. The first step starts the search from a. Before
        // the result arrives, somebody moves the robot to c. The plan (go a b)
        // is now stale: the mission refuses it and plans again from c.
        robotik::GoalId const goal = robotik::require(mission.submit("(at b)"));
        robotik::stepMission(mission, 0.01_s);
        place = "c";
        robotik::run(mission, 3.0_s);

        // Step 4: check the plan, not only the place. The robot also reaches b
        // with the stale plan. The departure in the action shows the difference.
        robotik::PlanExecutor const* planner = mission.diagnostics().planner;
        if (!planner || planner->plan().size() != 1)
        {
            std::cerr << "Expected one action\n";
            return EXIT_FAILURE;
        }
        std::string const action = robotik::toPddl(planner->plan().front());
        std::cout << "Accepted action: " << action << ", observed place: " << place << '\n';
        bool const done = mission.goalState(goal) == robotik::GoalState::Reached;
        return done && action == "(go c b)" && place == "b" ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
