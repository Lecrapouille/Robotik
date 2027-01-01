// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 12-WriteSkill.cpp
//! Register the skill in Wave.hpp once and run it twice.
//!
//! Read Wave.hpp first: it contains the skill, a class with three methods.
//! This program adds it to a mission and checks that it can run again.
// ****************************************************************************

#include "RobotIK/Mission/Run.hpp"
#include "Wave.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: open a world file. The path starts at the repository root.
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openWorld(lesson::ARM_WORLD));

        // Step 2: add our skill, as lesson 11 did with a skill of RobotIK.
        robotik::SkillId const wave = lesson::addWave(simulation->mission());

        // Step 3: run the same skill two times. The scheduler calls `reset`
        // before each run. Without it, the second run would end at once,
        // because the swings of the first run would still be counted.
        robotik::JointSet const& joints = simulation->cell().robot().joints();
        robotik::Revolute const base = joints.requireRevolute("joint1");
        for (int run = 1; run <= 2; ++run)
        {
            if (robotik::run(*simulation, wave, 20.0_s) !=
                robotik::SkillState::Succeeded)
            {
                std::cerr << "Wave failed on run " << run << '\n';
                return EXIT_FAILURE;
            }

            // The last swing goes to -0.5 rad: the arm must be there.
            double const angle = joints.position(base).value();
            std::cout << "Wave " << run << " ended at " << angle << " rad\n";
            if (std::abs(angle + 0.5) > 0.03)
            {
                return EXIT_FAILURE;
            }
        }
        return EXIT_SUCCESS;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
