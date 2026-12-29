// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "../../demos/common/ArmMotion.hpp"
#include "../../demos/common/PlanarMotion.hpp"
#include "main.hpp"

#include <numbers>

// -----------------------------------------------------------------------------
TEST(DemoMotion, ClampsProgressAndKeepsTheMidpoint)
{
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(-0.2), 0.0);
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(0.0), 0.0);
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(0.25), 0.103515625);
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(0.5), 0.5);
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(1.0), 1.0);
    EXPECT_DOUBLE_EQ(demo_motion::minimumJerk(1.2), 1.0);
}

// -----------------------------------------------------------------------------
TEST(DemoMotion, ConvertsWorldVelocityToBodyAxesWithoutChangingTurnRate)
{
    auto const yaw = robotik::Radians(std::numbers::pi / 2.0);
    auto const command = demo_motion::inBase(yaw, 0.4, 0.3, -0.2);
    EXPECT_NEAR(command.forward.value(), 0.3, 1e-12);
    EXPECT_NEAR(command.lateral.value(), -0.4, 1e-12);
    EXPECT_DOUBLE_EQ(command.yaw.value(), -0.2);
}
