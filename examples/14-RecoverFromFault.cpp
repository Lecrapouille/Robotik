// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 14-RecoverFromFault.cpp
//! Break the arm during a skill, repair it and start the skill again.
//!
//! A robot that works only when all its devices work is not tested. In a
//! simulation you can break a device at a chosen time, and always at the same
//! time. The scheduler sees the same thing as with a real fault.
// ****************************************************************************

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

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
        // Step 1: the skill of lesson 11. It needs the resource "arm".
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openRobot(
                "robotik.robots.generic.arm6.arm_6axis"));
        robotik::SkillScheduler& skills = simulation->mission().skills();
        robotik::ResourceManager& resources = simulation->cell().resources();
        robotik::SkillId const raise = skills.add<robotik::MoveJointSkill>(
            { .name = "Raise" }, "joint2", 0.8_rad);

        // Step 2: start the skill and let it run for 0.2 s. The ticket (RunId)
        // names this run: the next runs of the same skill have other tickets.
        simulation->mission().start();
        robotik::RunId const broken = skills.request(raise);
        for (int tick = 0; tick < 20; ++tick)
        {
            simulation->step(0.01_s);
        }
        if (skills.state(broken) != robotik::SkillState::Running)
        {
            std::cerr << "The skill is not running\n";
            return EXIT_FAILURE;
        }

        // Step 3: break the arm. At the next step the scheduler stops the skill:
        // it calls `cancel`, then the run fails because it lost its resource.
        resources.fail("arm");
        simulation->step(0.01_s);
        std::cout << "During the fault: " << robotik::toString(skills.state(broken))
                  << ", " << robotik::toString(skills.reason(broken)) << '\n';
        bool const stopped =
            skills.state(broken) == robotik::SkillState::Failed &&
            skills.reason(broken) == robotik::SkillReason::ResourceLost;

        // Step 4: ask again during the fault. The scheduler refuses at once, and
        // the reason is different: the skill did not start.
        robotik::RunId const refused = skills.request(raise);
        simulation->step(0.01_s);
        std::cout << "Second request: " << robotik::toString(skills.state(refused))
                  << ", " << robotik::toString(skills.reason(refused)) << '\n';
        bool const unavailable =
            skills.reason(refused) == robotik::SkillReason::Unavailable;

        // Step 5: repair the arm, then run the skill to its end. The arm starts
        // from the place where it stopped. A behavior tree can do this decision
        // (lesson 15).
        resources.restore("arm");
        robotik::SkillState const repaired =
            robotik::run(*simulation, raise, 10.0_s);
        std::cout << "After the repair: " << robotik::toString(repaired) << '\n';
        return stopped && unavailable && repaired == robotik::SkillState::Succeeded
                   ? EXIT_SUCCESS
                   : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
