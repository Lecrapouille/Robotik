// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 08-WriteSkill.cpp
//! Register the skill in Wave.hpp once and run it twice.
// ****************************************************************************

#include "RobotIK/Mission/Run.hpp"
#include "Wave.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        auto simulation =
            robotik::require(robotik::Simulation::openWorld(lesson::ARM_WORLD));
        auto const wave = lesson::addWave(simulation->mission());

        // Reusing the same skill lets us check that reset starts a new gesture.
        auto& joints = simulation->cell().robot().joints();
        auto const base = joints.requireRevolute("joint1");
        for (int run = 1; run <= 2; ++run)
        {
            if (robotik::run(*simulation, wave, 20.0_s) !=
                robotik::SkillState::Succeeded)
            {
                std::cerr << "Wave failed on run " << run << '\n';
                return 2;
            }
            double const angle = joints.position(base).value();
            std::cout << "Wave " << run << " ended at " << angle << " rad\n";
            if (std::abs(angle + 0.5) > 0.03)
            {
                return 2;
            }
        }
        return 0;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
