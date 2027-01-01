// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 18-LearnFact.cpp
//! Give the planner a missing fact and retry the same goal.
//!
//! Lesson 17 planned without a robot. Here a plan moves an arm that sorts fruit
//! into boxes. The arm sees the pear but does not know in which box it goes. It
//! fails, an operator tells the answer, and it succeeds.
// ****************************************************************************

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/Observers.hpp"
#include "RobotIK/Autonomy/Skills/ObjectSkills.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Connect the predicates and actions of sorter.domain.pddl to the simulated arm.
static void configureSorter(robotik::Mission& p_mission)
{
    // Add the skills of an arm with a gripper: Hover, Reach, Grasp, Release.
    robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());
    robotik::PlanningDomain& domain = p_mission.planning();

    // Read the effects of actions from observations after each move.
    domain.observe("holding", robotik::observers::isHolding);
    domain.observe("hand_empty", robotik::observers::isHandEmpty);
    domain.observe("in", robotik::observers::isInside);

    // An action of the plan is a list of skills, done in order.
    // Argument 0 is the object. Argument 1 of place is the destination.
    domain.bind("pick", { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
    domain.bind("place", { "Hover({1})", "Release" });
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: use the table and the domain of the Sorter tutorial, without its
        // plugin.
        std::filesystem::path const root = "doc/tutorials/Sorter";
        robotik::MissionSpec spec;
        spec.knowledge.domain = root / "scenarios/sorter.domain.pddl";
        // The robot knows the true positions of the objects: no camera here.
        spec.perception.fidelity = robotik::PerceptionFidelity::Truth;
        // What the robot knows at the start: the box of the apple, and only it.
        spec.knowledge.facts = {
            robotik::require(robotik::parseLiteral("(belongs apple fruit_box)"))
        };
        std::unique_ptr<robotik::Simulation> simulation = robotik::require(
            robotik::Simulation::openWorld(root / "worlds/table.world.yaml",
                                           std::move(spec),
                                           configureSorter));

        // Step 2: sort the apple. It works, because the robot knows its box.
        // `run` with a text submits a goal and waits for its end.
        robotik::require(robotik::run(*simulation, "(sorted apple)", 60.0_s));
        std::cout << "Apple sorted. Trying the pear.\n";

        // Step 3: sort the pear. The robot sees it, but no fact gives its box: the
        // planner finds no plan. The failure is the result that we expect. It
        // is in a Result<void>, with its reason.
        robotik::Result<void> const attempt =
            robotik::run(*simulation, "(sorted pear)", 60.0_s);
        if (attempt)
        {
            std::cerr << "Unexpected success before teaching the destination\n";
            return EXIT_FAILURE;
        }
        std::cout << "First attempt failed: " << attempt.error() << '\n';

        // Step 4: the operator gives the fact. Then ask for the same goal again.
        // The program did not change: only the knowledge did.
        simulation->mission().learn(
            { "belongs", { "pear", "fruit_box" }, "operator" });
        robotik::require(robotik::run(*simulation, "(sorted pear)", 60.0_s));

        // Step 5: check in the simulator that the pear is really in the box.
        if (simulation->requireQuery("inside", { "pear", "fruit_box" }) != 1.0)
        {
            std::cerr << "The simulated pear is outside the fruit box\n";
            return EXIT_FAILURE;
        }
        std::cout << "Pear verified in the fruit box.\n";
        return EXIT_SUCCESS;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
