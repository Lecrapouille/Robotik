// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// ****************************************************************************
//! @file 19-ViewScenario.cpp
//! Show a scenario of a plugin in a window, without the panels of robotik-sim.
//!
//! The simulation of lesson 18 knows no window. A viewer watches it from
//! outside: the run gives the same result with or without the window.
//!
//! @code
//! ./build/linux-gcc-debug/bin/robotik-example-view <scenario>
//! @endcode
//! for example build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/
//! scenarios/pick_and_place.scenario.yaml.
//!
//! The run ends by its verdict, after 60 s, or when you close the window.
// ****************************************************************************

#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Viewer/Viewer.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

// -----------------------------------------------------------------------------
//! Opens the window, then the scenario with its view, and steps it in real
//! time until the window closes or the run ends.
//! @return EXIT_SUCCESS when the run passed, EXIT_FAILURE when it failed, or why
//!   it could not start.
static robotik::Result<int> run(char const* p_scenario)
{
    using namespace robotik::literals;
    // Step 1: open the window, then the scenario. ROBOTIK_TRY_LET declares the
    // variable, or leaves the function with the error: no exception here.
    // Step 2: the window watches the simulation before its first step, because
    // the cameras of the robot can need its pictures.
    ROBOTIK_TRY_LET(viewer, robotik::Viewer::open({ .title = "RobotIK view" }));
    ROBOTIK_TRY_LET(simulation, robotik::Simulation::openPlugin(p_scenario));
    viewer.watch(simulation->feed());

    // Step 3: the loop. A simulation goes as fast as the computer can. To see it
    // in real time, make a step of 10 ms, draw, then wait until your clock
    // reaches the time of the simulation.
    std::chrono::steady_clock::time_point const start = std::chrono::steady_clock::now();
    while (viewer.isOpen() && !simulation->finished() &&
           simulation->time() < 60.0_s)
    {
        simulation->step(0.01_s);
        viewer.draw(simulation->time());
        std::this_thread::sleep_until(
            start + std::chrono::duration<double>(simulation->time().value()));
    }

    // Step 4: close the run, also when the window was closed before the end.
    simulation->conclude();
    return simulation->passed() ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    if (p_argc != 2)
    {
        std::cerr << "usage: " << p_argv[0] << " <scenario of a plugin>.scenario.yaml\n";
        return EXIT_FAILURE;
    }
    robotik::Result<int> const done = run(p_argv[1]);
    if (!done)
    {
        std::cerr << done.error() << '\n';
        return EXIT_FAILURE;
    }
    return done.value();
}
