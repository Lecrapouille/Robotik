// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 25-Teleoperate.cpp
//! Move an arm by hand: a second arm, with other gears, copies it.
//!
//! The SO-101 is a small open-source arm with six servomotors. It is used in
//! pairs. A person moves the leader by hand, without power. The follower copies
//! the angles and does the work.
//!
//! The two arms have the same joints but not the same gearboxes. In the
//! follower, a motor makes 345 turns for one turn of the joint: it is strong. In
//! the leader, several motors make 191 or 147 turns only: they are easier to
//! turn by hand. An inertia seen through a gearbox of ratio N is N² times larger.
//! So is the friction of the motor.
//!
//! The application knows the angles of the joints only. The gearboxes belong to
//! the driver: change them, and the loop that copies the angles is the same.
//!
//! This program runs without hardware. The ratios are those of the SO-101. The
//! model is simple: six independent joints, no gravity, and values for the rotor
//! that are plausible but not measured.
// ****************************************************************************

#include "generated/robots/Follower.hpp"
#include "generated/robots/Leader.hpp"

#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"
#include "common/SimulatedServos.hpp"
#include "common/So101.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

using namespace robotik::literals;

// -----------------------------------------------------------------------------
//! Steps the cell, 10 ms.
static void step(robotik::RoboticCell& p_cell)
{
    if (p_cell.step(0.01_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        throw std::runtime_error("The cell stopped before the end");
    }
}

// -----------------------------------------------------------------------------
//! Pushes every joint of an arm without power during 0.5 s.
//! @return The angle of the wrist.
static robotik::Radians turnedByHand(robotik::HardwareProfile const& p_hardware)
{
    robotik::RoboticCell cell;
    std::unique_ptr<GearedServos> servos =
        std::make_unique<GearedServos>(p_hardware);
    GearedServos& motors = *servos;
    robots::leader::View const arm =
        robotik::require(robots::leader::create(cell, std::move(servos)));
    robotik::require(cell.activate());
    arm.release();
    motors.push(robotik::Torque(0.03));
    for (int tick = 0; tick < 50; ++tick)
    {
        step(cell);
    }
    return arm.wrist_roll().position();
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: why two sets of gears? Push two arms with the same hand.
    robotik::Radians const light = turnedByHand(robots::leader::hardware());
    robotik::Radians const heavy = turnedByHand(robots::follower::hardware());
    std::cout << "Same push on the wrist: " << light << " with 1/147, " << heavy
              << " with 1/345\n";

    // Step 2: one cell with the two arms. They share the clock: an angle read
    // and its copy belong to the same step.
    robotik::RoboticCell cell;
    std::unique_ptr<GearedServos> servos =
        std::make_unique<GearedServos>(robots::leader::hardware());
    GearedServos& pushed = *servos;
    robots::leader::View const leader =
        robotik::require(robots::leader::create(cell, std::move(servos)));
    robots::follower::View const follower =
        robotik::require(robots::follower::create(
            cell,
            std::make_unique<GearedServos>(robots::follower::hardware())));
    robotik::require(cell.activate());
    so101::Axes const from = so101::axesOf(leader);
    so101::Axes const to = so101::axesOf(follower);

    // Step 3: the leader has no power. A released joint is free.
    leader.release();

    // Step 4: the hand pushes to one side for 1 s, then back with half of the
    // force. It then leaves the arm, and the follower finishes its movement.
    double worst = 0.0;
    for (int tick = 0; tick < 400; ++tick)
    {
        double const time = 0.01 * tick;
        double const force = time < 1.0 ? 0.03 : 0.015;
        double const torque =
            time < 2.0 ? force * std::sin(std::numbers::pi * time) : 0.0;
        pushed.push(robotik::Torque(torque));

        // The teleoperation is this loop: read an angle, give it as a target.
        // No ratio here: the gearboxes belong to the driver.
        for (std::size_t i = 0; i < so101::COUNT; ++i)
        {
            robotik::Radians const angle = from[i].position();
            to[i].moveTo(angle);
            worst =
                std::max(worst, std::abs((angle - to[i].position()).value()));
        }
        step(cell);
    }

    // Step 5: compare the two arms at the end.
    bool copied = true;
    for (std::size_t i = 0; i < so101::COUNT; ++i)
    {
        robotik::Radians const wanted = from[i].position();
        robotik::Radians const reached = to[i].position();
        std::cout << from[i].name() << ": leader " << wanted << ", follower "
                  << reached << '\n';
        copied = copied && robotik::isNear(wanted, reached, 0.02_rad);
    }
    bool const moved =
        !robotik::isNear(leader.wrist_roll().position(), 0.0_rad, 0.1_rad);
    std::cout << "Largest delay of the follower: " << worst << " rad\n";
    return light > 2.0 * heavy && moved && copied ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
