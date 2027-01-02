// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 00-InspectRobot.cpp
//! Discover the joints of a simulated arm without commanding any movement.
//!
//! The URDF names the joints. In robots/worlds/arm6.world.yaml the line
//! `shoulder: joint2` adds a C++ name. Build robotik-example-inspect and
//! open build/linux-gcc-debug/gen/generated/Arm6.hpp to see both methods.
// ****************************************************************************

#include "generated/Arm6.hpp"

#include "RobotIK/Simulation/Scene/RobotScene.hpp"

#include "Lesson.hpp"

#include <cstdlib>
#include <iostream>

// -----------------------------------------------------------------------------
static int example()
{
    // The scene owns the simulated robot. View is the generated C++ interface
    // to that robot. It gives names to its parts even without a window.
    auto const [scene, arm] =
        robotik::require(robotik::simulate<robots::arm6::View>());

    // A generic inspector needs no knowledge of the names. The index is local
    // to this robot. A slide measures metres and a hinge measures radians.
    auto const& robot = scene->robot();
    auto const& joints = robot.joints();
    std::cout << robot.name() << " has " << joints.countJoints()
              << " joints and tool " << robot.tool() << '\n';
    for (robotik::JointId i = 0; i < joints.countJoints(); ++i)
    {
        std::cout << i << "  " << joints.name(i) << "  " << joints.position(i)
                  << (joints.isPrismatic(i) ? " m" : " rad") << '\n';
    }

    // The alias is a C++ accessor. The original model name is still joint2.
    auto const shoulder = arm.shoulder();
    std::cout << "arm.shoulder() selects " << shoulder.name() << '\n';
    bool const same = shoulder.handle().id() == arm.joint2().handle().id();
    return same && shoulder.name() == "joint2" ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
