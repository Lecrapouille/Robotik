// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 13-RunSkill.cpp
//! Give the joint motion to a skill with a deadline.
//!
//! A skill is one capability of the robot, with a start and an end: it succeeds,
//! it fails or it is cancelled. In lesson 2 you chose how long to wait. Here
//! the skill reads the measures and says when the joint has arrived.
// ****************************************************************************

#include "generated/robots/Arm6.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Mission/Run.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: open a simulation. It contains the cell (robot and physics) and
    // the mission (skills and decisions). This robot, `arm_6axis`, has an
    // actuator named `arm` that a skill can reserve.
    std::unique_ptr<robotik::Simulation> simulation =
        robotik::require(robotik::Simulation::openRobot(
            "robotik.robots.generic.arm6.arm_6axis"));

    // Step 2: add the skill to the scheduler. MoveJointSkill is part of
    // RobotIK. The first argument describes the skill, the others go to its
    // constructor: the joint and the target. With an angle for a joint that
    // slides, this line does not compile. The skill reserves the arm by
    // itself, so another skill cannot move the same joint. The SkillId is
    // the number of the skill. Nothing moves yet.
    // For several joints, use MoveJointsSkill with a JointPosture.
    robots::arm6::View const arm =
        robotik::require(robots::arm6::view(simulation->cell().robot()));
    robotik::Radians const target = 0.5_rad;
    robotik::SkillId const raise =
        simulation->mission().skills().add<robotik::MoveJointSkill>(
            { .name = "Raise" }, arm.shoulder(), target);

    // Step 3: run it. `run` makes the steps until the skill ends, or until
    // 10 s of simulated time.
    if (robotik::run(*simulation, raise, 10.0_s) !=
        robotik::SkillState::Succeeded)
    {
        std::cerr << "Raise did not succeed within 10 simulated seconds\n";
        return EXIT_FAILURE;
    }

    // Step 4: check the measured angle. The skill says that it succeeded; the
    // encoder must agree.
    robotik::Radians const angle = arm.shoulder().position();
    std::cout << "Raise succeeded at " << angle << '\n';
    return robotik::isNear(angle, target, 0.02_rad) ? EXIT_SUCCESS
                                                    : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
