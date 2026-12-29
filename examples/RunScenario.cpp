// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RunScenario.cpp
//! Run a packaged scenario headlessly and return its verdict.
// ****************************************************************************

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"

#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    try
    {
        if (p_argc != 2)
        {
            std::cerr << "Usage: " << p_argv[0] << " <packaged.scenario.yaml>\n";
            return 1;
        }
        auto package = robotik::require(
            robotik::StandaloneSimulation::openPlugin(p_argv[1]));
        auto const& simulation = package.simulation();

        // Run to the end, 60 simulated seconds at most.
        // The scenario owns the assertions. A failed assertion fails this process.
        bool const passed = package.run(60.0_s);
        if (!simulation.finished())
        {
            std::cerr << "Example stopped at its 60 s simulation limit\n";
            return 2;
        }

        std::cout << (passed ? "PASS" : "FAIL") << " at "
                  << simulation.time().value() << " s\n";
        return passed ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
