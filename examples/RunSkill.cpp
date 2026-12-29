// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RunSkill.cpp
//! Give the joint motion to a skill with a deadline.
// ****************************************************************************

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Simulation/Package/StandaloneMission.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        auto world = robotik::require(robotik::StandaloneMission::openRobot(
            "robotik.robots.generic.arm6.arm_6axis"));
        auto& mission = world.mission();

        // The skill reserves the arm by itself: it knows which joint it moves.
        // The scheduler steps the skill until it ends or the deadline expires.
        auto const target = 0.5_rad;
        auto const raise = mission.skills().add<robotik::MoveJointSkill>(
            { .name = "Raise" }, "joint2", target);
        if (mission.run(raise, 10.0_s) != robotik::SkillState::Succeeded)
        {
            std::cerr << "Raise did not succeed within 10 simulated seconds\n";
            return 2;
        }

        // Verify the measured angle independently of the skill's return state.
        auto const& joints = mission.cell().robot().getJoints();
        auto const angle = joints.getPosition(joints.requireRevolute("joint2"));
        std::cout << "Raise succeeded at " << angle.value() << " rad\n";
        return std::abs((angle - target).value()) <= 0.02 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
