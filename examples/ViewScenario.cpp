// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.


// A program of a few lines that shows a scenario of a plugin in a window,
// without the panels of robotik-sim: robotik::Viewer over librobotik-viewer.
//
//   ./build/linux-gcc-debug/bin/robotik-example-view <scenario>
//
// for example build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/
// scenarios/pick_and_place.scenario.yaml.
//
// The window closes the run; the run ends by its verdict or after 60 s.

#include "RobotIK/Simulation/Package/StandaloneSimulation.hpp"
#include "RobotIK/Viewer/Viewer.hpp"

#include <chrono>
#include <iostream>
#include <thread>

// -----------------------------------------------------------------------------
//! Opens the window, then the scenario with its view, and steps it in real
//! time until the window closes or the run ends.
//! @return 0 when the run passed, 2 when it failed, 1 when it could not start.
static robotik::Result<int> run(char const* p_scenario)
{
    using namespace robotik::literals;
    // The window gives the OpenGL context; the simulation opens headless,
    // then the window watches it before its first step (the robot cameras
    // of a sensed scenario get their pictures from it).
    ROBOTIK_TRY_LET(viewer, robotik::Viewer::open({ .title = "RobotIK view" }));
    ROBOTIK_TRY_LET(simulation, robotik::StandaloneSimulation::openPlugin(p_scenario));
    viewer.watch(simulation.getFeed());
    // The window does not wait for the screen: the loop keeps its pace. One
    // step of 10 ms, then wait until the wall clock reaches the time of the
    // simulation: real time.
    auto const start = std::chrono::steady_clock::now();
    while (viewer.isOpen() && !simulation.simulation().finished() &&
           simulation.simulation().time() < 60.0_s)
    {
        simulation.step(0.01_s);
        viewer.draw(simulation.simulation().time());
        std::this_thread::sleep_until(
            start + std::chrono::duration<double>(simulation.simulation().time().value()));
    }
    simulation.simulation().conclude();
    return simulation.simulation().passed() ? 0 : 2;
}

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    if (p_argc != 2)
    {
        std::cerr << "usage: " << p_argv[0] << " <scenario of a plugin>.scenario.yaml\n";
        return 1;
    }
    robotik::Result<int> const done = run(p_argv[1]);
    if (!done)
    {
        std::cerr << done.error() << '\n';
        return 1;
    }
    return done.value();
}
