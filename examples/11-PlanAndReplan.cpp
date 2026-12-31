// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 11-PlanAndReplan.cpp
//! Change the observed departure point while a plan is pending.
// ****************************************************************************

#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <exception>
#include <iostream>
#include <string>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // A logical world needs a clock but no URDF or physics engine.
        std::string place = "a";
        robotik::RoboticCell cell;
        robotik::MissionSpec spec;
        spec.knowledge.domain = "examples/walk.domain.pddl";
        spec.planner.latency = 0.1_s;
        robotik::require(cell.activate());
        robotik::Mission mission(cell, spec, { { "a", "place" },
                                              { "b", "place" },
                                              { "c", "place" } });

        // Read the current place. The second argument of go is the destination.
        auto& domain = mission.planning();
        domain.observe("at", [&place](robotik::CellContext const&, robotik::Args p_args)
                       { return p_args[0] == place; });
        domain.bind("go", { "Go({1})" });
        mission.skills().add({ .name = "Go(?to)" },
                             robotik::instantAction([&place](robotik::Args p_args)
                             {
                                 place = p_args[0];
                                 return true;
                             }));

        // Start planning at a. Before the result arrives, move the robot to c.
        auto const goal = robotik::require(mission.submit("(at b)"));
        robotik::stepMission(mission, 0.01_s);
        place = "c";
        robotik::run(mission, 3.0_s);

        // Reaching b alone would hide a stale departure point.
        auto const* planner = mission.diagnostics().planner;
        if (!planner || planner->plan().size() != 1)
        {
            std::cerr << "Expected one action\n";
            return 2;
        }
        auto const action = robotik::toPddl(planner->plan().front());
        std::cout << "Accepted action: " << action << ", observed place: " << place << '\n';
        bool const done = mission.goalState(goal) == robotik::GoalState::Reached;
        return done && action == "(go c b)" && place == "b" ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
