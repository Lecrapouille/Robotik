// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 15-BehaviorTree.cpp
//! Let a sequence call Home, Wave and Home again.
//!
//! A behavior tree decides which skill runs next. It is a YAML file: you change
//! the order of the actions without a new compilation. This one is a sequence.
//! It runs its children in order and stops at the first failure.
// ****************************************************************************

#include "RobotIK/Mission/Run.hpp"
#include "Wave.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: say what controls the mission. Here, the file of the tree.
        robotik::MissionSpec spec;
        spec.controller.behavior_tree =
            "doc/tutorials/HelloWorld/scenarios/skills.bt.yaml";

        // Step 2: open the world with this mission. The tree calls the skills by
        // their names, so each name must exist when the tree is loaded. RobotIK
        // gives Home. The function below adds Wave before the tree is read.
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openWorld(
                lesson::ARM_WORLD,
                std::move(spec),
                [](robotik::Mission& p_mission) { lesson::addWave(p_mission); }));

        // Step 3: run until the tree ends, 30 s at most. No skill is named here:
        // the tree chooses.
        robotik::Status const status = robotik::run(*simulation, 30.0_s);

        // Step 4: check that Wave ran. The success of the tree is not a proof: a
        // tree without Wave also succeeds. The query answers 1 for true.
        bool const waved =
            simulation->requireQuery("skill_succeeded", { "Wave" }) == 1.0;
        std::cout << "Wave succeeded: " << std::boolalpha << waved << '\n';
        return status == robotik::Status::SUCCESS && waved ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
