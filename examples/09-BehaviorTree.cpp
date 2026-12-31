// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 09-BehaviorTree.cpp
//! Let a sequence call Home, Wave and Home again.
// ****************************************************************************

#include "RobotIK/Mission/Run.hpp"
#include "Wave.hpp"

#include <exception>
#include <iostream>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        robotik::MissionSpec spec;
        spec.controller.behavior_tree =
            "doc/tutorials/HelloWorld/scenarios/skills.bt.yaml";

        // Register the custom action before the tree resolves its names.
        auto simulation = robotik::require(robotik::Simulation::openWorld(
            lesson::ARM_WORLD,
            std::move(spec),
            [](robotik::Mission& p_mission) { lesson::addWave(p_mission); }));

        // A successful tree alone would also pass if someone removed Wave.
        auto const status = robotik::run(*simulation, 30.0_s);
        bool const waved =
            simulation->requireQuery("skill_succeeded", { "Wave" }) == 1.0;
        std::cout << "Wave succeeded: " << std::boolalpha << waved << '\n';
        return status == robotik::Status::SUCCESS && waved ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
