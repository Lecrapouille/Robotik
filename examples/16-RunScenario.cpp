// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 16-RunScenario.cpp
//! Run a packaged scenario without a window and return its verdict.
//!
//! A scenario puts in one file what the lessons before wrote in C++: the world,
//! the mission, and the conditions of the success (assertions). It belongs to a
//! plugin, a folder with its own compiled code.
// ****************************************************************************

#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    try
    {
        // The path of the scenario is the only argument of the program.
        if (p_argc != 2)
        {
            std::cerr << "Usage: " << p_argv[0] << " <packaged.scenario.yaml>\n";
            return EXIT_FAILURE;
        }

        // Step 1: open the scenario. This call finds the plugin of the file, loads
        // its library, builds the world and adds the skills of the plugin.
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openPlugin(p_argv[1]));

        // Step 2: run to the end, 60 simulated seconds at most. The scenario
        // decides if the run passed. This program contains no criterion.
        bool const passed = simulation->run(60.0_s);
        if (!simulation->finished())
        {
            std::cerr << "Example stopped at its 60 s simulation limit\n";
            return EXIT_FAILURE;
        }

        // Step 3: give the verdict to the caller with the exit code. A script or
        // the continuous integration can read it.
        std::cout << (passed ? "PASS" : "FAIL") << " at "
                  << simulation->time().value() << " s\n";
        return passed ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
