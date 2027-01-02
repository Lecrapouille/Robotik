// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 29-RecoverHardware.cpp
//! Two arms on two cables: the wrong calibration, a cable unplugged, an arm
//! moved by hand, another machine in its place, then the work again.
//!
//! Lesson 25 copied an arm on another one, when all went well. This program is the
//! same work on a bad day. Each time, the question is the same: does the
//! program still know where the arm is, and which arm it is? If not, the
//! motors get no target until a person has looked.
//!
//! | What happens | What the runtime does |
//! |--------------|-----------------------|
//! | The calibration is the one of the other arm | It refuses to start |
//! | The cable is out | The arm is lost, the other one still works |
//! | The cable is back | It holds the arm where it is, and waits |
//! | The cable is on another machine | It refuses the acknowledgement |
//! | A person acknowledges the right machine | It obeys new targets |
//!
//! One thing is the work of the program: after the repair, the two arms are far
//! from each other. To copy at once would throw the follower across the table.
//!
//! The numbers of the motors and their gearboxes come from
//! robots/worlds/so101.world.yaml: robotik-gen wrote them in the headers below.
//! The machines are in common/SimulatedBus.hpp, their errors are invented.
// ****************************************************************************

#include "generated/robots/Follower.hpp"
#include "generated/robots/Leader.hpp"

#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"
#include "common/SimulatedBus.hpp"
#include "common/So101.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>

using namespace robotik::literals;
using StepStatus = robotik::RobotRuntime::StepStatus;

//! The joint that this lesson follows, in the table of the axes.
static constexpr std::size_t PAN = 0U;
//! Two joints further apart than it are not copied.
static constexpr robotik::Radians TOGETHER = 0.05_rad;

// ****************************************************************************
//! The program: the follower copies the leader, when it may.
// ****************************************************************************
struct Teleoperation
{
    robotik::RoboticCell& cell; //!< The two arms.
    so101::Axes leader;         //!< Joints moved by a hand.
    so101::Axes follower;       //!< Joints that copy them.

    // -----------------------------------------------------------------------------
    //! @return The largest angle between the two arms.
    [[nodiscard]] robotik::Radians distance() const
    {
        double largest = 0.0;
        for (std::size_t i = 0; i < so101::COUNT; ++i)
        {
            robotik::Radians const gap =
                leader[i].position() - follower[i].position();
            largest = std::max(largest, std::abs(gap.value()));
        }
        return robotik::Radians(largest);
    }

    // -----------------------------------------------------------------------------
    //! Copies the leader for some periods of 10 ms. The loop does not stop when
    //! an arm is lost: this is how it sees that the cable is back.
    //! @return The state of the cell at the end.
    StepStatus copy(int p_periods) const
    {
        StepStatus status = StepStatus::OK;
        for (int period = 0; period < p_periods; ++period)
        {
            for (std::size_t i = 0; i < so101::COUNT; ++i)
            {
                follower[i].moveTo(leader[i].position());
            }
            status = cell.step(0.01_s);
        }
        return status;
    }

    // -----------------------------------------------------------------------------
    //! Brings the follower to the leader, at 0.3 rad/s at most. The target goes
    //! forward by a small angle at each period: it is never far from the joint.
    //! @return False when it is not there after 10 s, or when an arm is lost.
    [[nodiscard]] bool bringTogether() const
    {
        double const most = 0.3 * 0.01; // rad in one period
        std::array<double, so101::COUNT> target{};
        for (std::size_t i = 0; i < so101::COUNT; ++i)
        {
            target[i] = follower[i].position().value();
        }
        for (int period = 0; period < 1000 && distance() > TOGETHER; ++period)
        {
            for (std::size_t i = 0; i < so101::COUNT; ++i)
            {
                double const gap = leader[i].position().value() - target[i];
                target[i] += std::clamp(gap, -most, most);
                follower[i].moveTo(robotik::Radians(target[i]));
            }
            if (cell.step(0.01_s) != StepStatus::OK)
            {
                return false;
            }
        }
        return distance() <= TOGETHER;
    }
};

// -----------------------------------------------------------------------------
//! Prints what happened, what the person who repairs must know, and the result
//! of the check.
//! @return @p p_right.
static bool report(char const* p_what,
                   robotik::RoboticCell const& p_cell,
                   char const* p_check,
                   bool p_right)
{
    std::cout << p_what << '\n';
    for (std::string const& fault : p_cell.describeFaults())
    {
        std::cout << "  " << fault << '\n';
    }
    std::cout << "  " << (p_right ? "yes" : "NO") << ": " << p_check << '\n';
    return p_right;
}

// -----------------------------------------------------------------------------
//! @return True when a joint of a machine really is at an angle.
static bool isAt(Machine const& p_machine, robotik::Radians p_angle)
{
    return robotik::isNear(p_machine.angle(PAN), p_angle, 0.01_rad);
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the two arms of the work, and a spare one on the shelf. In the
    // workshop, each arm of the work gets its calibration. In your program the
    // calibrations are two files (lesson 28).
    Machine hand{ "L-0012",
                  robots::leader::hardware(),
                  { 0.10, -0.20, 0.05, 0.00, 0.15, -0.05 } };
    Machine worker{ "F-0031",
                    robots::follower::hardware(),
                    { -0.15, 0.25, 0.00, 0.10, -0.05, 0.20 } };
    Machine spare{ "F-0044",
                   robots::follower::hardware(),
                   { 0.05, 0.05, -0.10, 0.20, 0.00, 0.10 } };
    robotik::Calibration const of_hand = calibrate(hand, robots::leader::URDF);
    robotik::Calibration const of_worker =
        calibrate(worker, robots::follower::URDF);

    Cable first{ &hand };
    Cable second{ &worker };
    robotik::RoboticCell cell;
    robots::leader::View const leader = robotik::require(robots::leader::create(
        cell, std::make_unique<BusDriver>(first, robots::leader::hardware())));
    robots::follower::View const follower =
        robotik::require(robots::follower::create(
            cell,
            std::make_unique<BusDriver>(second, robots::follower::hardware())));
    // The follower holds its joints. The leader has no power: a hand moves it.
    follower.hold();
    leader.release();
    robotik::RobotRuntime& leads = cell.requireRuntime(robots::leader::ID);
    robotik::RobotRuntime& follows = cell.requireRuntime(robots::follower::ID);

    // Step 2: somebody exchanged the two files. The model is the same, so only
    // the number of the machine shows the mistake. Without this check the
    // shoulder would be wrong by 0.45 rad.
    robotik::require(leads.setCalibration(of_worker));
    robotik::require(follows.setCalibration(of_hand));
    robotik::Result<void> const exchanged = cell.activate();
    std::cout << (exchanged ? "accepted" : exchanged.error()) << '\n';
    bool right = report("The calibrations are exchanged",
                        cell,
                        "the cell did not start",
                        !exchanged);

    // Step 3: the right files. The follower starts where it is, then works.
    robotik::require(leads.setCalibration(of_hand));
    robotik::require(follows.setCalibration(of_worker));
    robotik::require(cell.activate());
    Teleoperation const work{ cell,
                              so101::axesOf(leader),
                              so101::axesOf(follower) };
    hand.turn(PAN, 0.4_rad);
    right = report("The right calibrations",
                   cell,
                   "the follower copies the leader",
                   work.bringTogether() && work.copy(50) == StepStatus::OK &&
                       isAt(worker, 0.4_rad)) &&
            right;

    // Step 4: the cable of the follower is out. Its arm is lost, and the program
    // says it. The leader still gives its measures.
    second.machine = nullptr;
    hand.turn(PAN, -0.2_rad);
    right =
        report("The cable of the follower is out",
               cell,
               "the leader is still measured",
               work.copy(20) == StepStatus::UNHEALTHY &&
                   robotik::isNear(
                       leader.shoulder_pan().position(), -0.2_rad, 0.01_rad)) &&
        right;

    // Step 5: meanwhile, a person moves the follower. Then the cable is back. The
    // targets of `copy` do not go out: the arm stays where the hand put it, and
    // does not go back to where it was before the loss.
    worker.turn(PAN, 1.0_rad);
    second.machine = &worker;
    right = report("The cable is back",
                   cell,
                   "the follower waits where the hand put it",
                   work.copy(50) == StepStatus::UNHEALTHY &&
                       isAt(worker, 1.0_rad)) &&
            right;

    // Step 6: the person takes the spare arm in place of this one, and presses the
    // button. The calibration of the program is not for this machine.
    spare.turn(PAN, 0.5_rad);
    second.machine = &spare;
    robotik::Result<void> const replaced = cell.acknowledge();
    std::cout << (replaced ? "accepted" : replaced.error()) << '\n';
    work.copy(50);
    right = report("Another machine",
                   cell,
                   "the other machine does not move",
                   !replaced && isAt(spare, 0.5_rad)) &&
            right;

    // Step 7: the right arm again, and the button again. The first period moves
    // nothing: the old target is forgotten.
    second.machine = &worker;
    robotik::require(cell.acknowledge());
    right =
        report("The right machine, acknowledged",
               cell,
               "the follower did not jump",
               cell.step(0.01_s) == StepStatus::OK && isAt(worker, 1.0_rad)) &&
        right;

    // Step 8: the agreement says that the follower may move, not that it may copy.
    // The arms are 1.2 rad apart: bring them together slowly first.
    std::cout << "The arms are " << work.distance() << " apart\n";
    bool const near = work.distance() <= TOGETHER;
    bool const together = work.bringTogether();
    right = report("The arms come together, then the work starts again",
                   cell,
                   "the follower copies the leader again",
                   !near && together && work.copy(50) == StepStatus::OK &&
                       isAt(worker, -0.2_rad)) &&
            right;
    return right ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
