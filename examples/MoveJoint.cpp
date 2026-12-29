// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MoveJoint.cpp
//! Command one joint and compare the measured angle with the target.
// ****************************************************************************

#include "RobotIK/Simulation/Scene/StandaloneRobot.hpp"

#include <cmath>
#include <exception>
#include <iostream>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // A revolute joint takes an angle. Resolve its typed handle once.
        auto arm = robotik::require(robotik::StandaloneRobot::open(
            "robotik.robots.generic.arm6.robot_6axis"));
        auto& joints = arm.robot().getJoints();
        auto const joint = joints.requireRevolute("joint2");
        auto const target = 0.3_rad;
        joints.moveTo(joint, target);

        // The target stays active while the simulated motor catches up.
        for (int tick = 0; tick < 400; ++tick)
        {
            if (arm.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
            {
                std::cerr << "Robot stopped at tick " << tick << '\n';
                return 1;
            }
        }

        auto const angle = joints.getPosition(joint);
        std::cout << "joint2 measured " << angle.value() << " rad, target "
                  << target.value() << " rad\n";
        return std::abs((angle - target).value()) <= 0.02 ? 0 : 2;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return 1;
    }
}
