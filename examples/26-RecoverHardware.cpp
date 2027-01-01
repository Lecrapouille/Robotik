// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 26-RecoverHardware.cpp
//! Two arms on two cables: the wrong calibration, a cable unplugged, an arm
//! moved by hand, another machine in its place, then the work again.
//!
//! Lesson 22 copied an arm on another one, when all went well. This program is the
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
//! The numbers of the motors and their gearboxes come from
//! robots/worlds/so101.world.yaml: robotik-gen wrote them in the headers below.
//! The machines are simulated in this file, their errors are invented.
// ****************************************************************************

#include "robots/Follower.hpp"
#include "robots/Leader.hpp"

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

using namespace robotik::literals;

//! Number of motors of an arm.
static constexpr std::size_t COUNT = 6U;
//! Places of two motors in the list of the profile.
static constexpr std::size_t PAN = 0U;
static constexpr std::size_t LIFT = 1U;

// ****************************************************************************
//! An arm that exists without the program. Its encoders are on the motors,
//! before the gearboxes, and each one was mounted with an error.
// ****************************************************************************
struct Machine
{
    std::string serial;                //!< Number on its plate.
    robotik::HardwareProfile hardware; //!< Its motors and its gearboxes.
    std::array<double, COUNT> errors;  //!< Of the encoders, at the joint (rad).
    std::array<double, COUNT> rotors{}; //!< Read by the encoders (rad).

    // -----------------------------------------------------------------------------
    //! @return Where a joint really is. The program cannot call this.
    [[nodiscard]] robotik::Radians angle(std::size_t p_motor) const
    {
        return robotik::toJoint(hardware.motors[p_motor],
                                robotik::Radians(rotors[p_motor])) -
               robotik::Radians(errors[p_motor]);
    }

    // -----------------------------------------------------------------------------
    //! A hand puts a joint at an angle.
    void turn(std::size_t p_motor, robotik::Radians p_angle)
    {
        rotors[p_motor] =
            robotik::toMotor(hardware.motors[p_motor],
                             p_angle + robotik::Radians(errors[p_motor]))
                .value();
    }
};

// ****************************************************************************
//! A cable, and the machine at its end. Null: the cable is out.
// ****************************************************************************
struct Cable
{
    Machine* machine = nullptr;
};

// ****************************************************************************
//! The driver of one arm. It knows its motors by the hardware profile, and
//! nothing of the calibration: this is the job of the runtime.
// ****************************************************************************
class BusDriver final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_cable Where the arm is connected. It must live longer.
    //! @param p_hardware The motors that the program expects.
    BusDriver(Cable& p_cable, robotik::HardwareProfile p_hardware)
        : m_cable(p_cable), m_hardware(std::move(p_hardware))
    {
    }

    // -----------------------------------------------------------------------------
    // The joint of each motor, found once by its name.
    void attach(robotik::RobotIo& p_io) override
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            m_axes[i] = p_io.requireRevolute(m_hardware.motors.at(i).joint);
        }
    }

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override {}

    // -----------------------------------------------------------------------------
    // Asked at the start and at each acknowledgement. Read the number in the
    // machine each time: a number kept in the driver would hide an exchange.
    [[nodiscard]] Identity identity() const override
    {
        return m_cable.machine == nullptr
                   ? Identity{}
                   : Identity{ "", m_cable.machine->serial };
    }

    // -----------------------------------------------------------------------------
    // Without cable, the runtime learns it here, and not by an exception.
    [[nodiscard]] Health health() const noexcept override
    {
        return m_cable.machine == nullptr
                   ? Health{ false, "the cable is unplugged" }
                   : Health{};
    }

    // -----------------------------------------------------------------------------
    // Sends the targets. The drive of each motor goes there at 2 rad/s at most.
    void write(robotik::RobotIo& p_io, robotik::Seconds p_dt) noexcept override
    {
        if (m_cable.machine == nullptr)
        {
            return;
        }
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            robotik::HardwareProfile::Motor const& motor = m_hardware.motors[i];
            robotik::JointId const id = m_axes[i].id();
            if (!robotik::isPositionMode(p_io.mode(id)))
            {
                continue; // No power in this motor: a hand can turn it.
            }
            double const wanted =
                robotik::toMotor(motor, robotik::Radians(p_io.target(id)))
                    .value();
            double const most = 2.0 * motor.ratio * p_dt.value();
            double& rotor = m_cable.machine->rotors[i];
            rotor += std::clamp(wanted - rotor, -most, most);
        }
    }

    // -----------------------------------------------------------------------------
    // Called in place of `write` when the runtime has no target that it may send.
    // Here the drives keep their last target. A real driver brakes, or cuts the
    // power.
    void standBy(robotik::RobotIo&, robotik::Seconds) noexcept override {}

    // -----------------------------------------------------------------------------
    // Without cable there is no new measure. Do not give the last one again: it
    // would say that the arm has not moved.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        if (m_cable.machine == nullptr)
        {
            return;
        }
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            p_io.measureJoint(
                m_axes[i],
                robotik::toJoint(m_hardware.motors[i],
                                 robotik::Radians(m_cable.machine->rotors[i])),
                robotik::AngularVelocity(0.0));
        }
    }

private:

    Cable& m_cable;
    robotik::HardwareProfile m_hardware;
    std::array<robotik::Revolute, COUNT> m_axes{}; //!< Joint of each motor.
};

// -----------------------------------------------------------------------------
//! In the workshop (lesson 25): a person puts the arm at zero with its marks,
//! and what the encoders read is their error.
//! The profile is not given to this robot: it asks for a calibration, and this
//! function makes it.
static robotik::Calibration calibrate(Machine& p_machine)
{
    for (std::size_t i = 0; i < COUNT; ++i)
    {
        p_machine.turn(i, 0.0_rad);
    }
    Cable cable{ &p_machine };
    robotik::RoboticCell workshop;
    robotik::RobotRuntime& arm =
        workshop.addRobot("arm", robotik::Urdf{ robots::leader::URDF });
    arm.connect(std::make_unique<BusDriver>(cable, p_machine.hardware));
    robotik::require(workshop.activate());

    robotik::Calibration calibration;
    calibration.model = arm.robot().model().name;
    calibration.serial = p_machine.serial;
    robotik::JointSet const& joints = arm.robot().joints();
    for (robotik::HardwareProfile::Motor const& motor :
         p_machine.hardware.motors)
    {
        calibration.offsets.set(
            motor.joint, -joints.position(joints.requireRevolute(motor.joint)));
    }
    return calibration;
}

// -----------------------------------------------------------------------------
//! The work: each joint of the follower goes where the one of the leader is.
//! Two robots, two classes: to exchange them does not compile.
static void copy(robots::leader::View const& p_leader,
                 robots::follower::View const& p_follower)
{
    p_follower.shoulder_pan().moveTo(p_leader.shoulder_pan().position());
    p_follower.shoulder_lift().moveTo(p_leader.shoulder_lift().position());
    p_follower.elbow_flex().moveTo(p_leader.elbow_flex().position());
    p_follower.wrist_flex().moveTo(p_leader.wrist_flex().position());
    p_follower.wrist_roll().moveTo(p_leader.wrist_roll().position());
    p_follower.gripper().moveTo(p_leader.gripper().position());
}

// -----------------------------------------------------------------------------
//! Does the work for some periods of 10 ms.
//! @return The state of the cell at the end. The loop does not stop at a bad
//!   one: this is how it sees that the cable is back.
static robotik::RobotRuntime::StepStatus
work(robotik::RoboticCell& p_cell,
     robots::leader::View const& p_leader,
     robots::follower::View const& p_follower,
     int p_periods)
{
    robotik::RobotRuntime::StepStatus status =
        robotik::RobotRuntime::StepStatus::OK;
    for (int period = 0; period < p_periods; ++period)
    {
        copy(p_leader, p_follower);
        status = p_cell.step(0.01_s);
    }
    return status;
}

// -----------------------------------------------------------------------------
//! Prints what the program sees, for the person who repairs.
static void print(char const* p_when, robotik::RoboticCell const& p_cell)
{
    std::cout << p_when << '\n';
    for (std::string const& fault : p_cell.describeFaults())
    {
        std::cout << "  " << fault << '\n';
    }
}

// -----------------------------------------------------------------------------
//! One check of this lesson.
//! @return @p p_right.
static bool check(char const* p_what, bool p_right)
{
    std::cout << "  " << (p_right ? "yes" : "NO") << ": " << p_what << '\n';
    return p_right;
}

// -----------------------------------------------------------------------------
static int example()
{
    // Step 1: the two arms of the work, and a spare one on the shelf. In the
    // workshop, each arm of the work gets its calibration. In your program the
    // calibrations are two files (lesson 25).
    Machine hand{ "L-0012",
                  robots::leader::hardware(),
                  { 0.10, -0.20, 0.05, 0.00, 0.15, -0.05 } };
    Machine worker{ "F-0031",
                    robots::follower::hardware(),
                    { -0.15, 0.25, 0.00, 0.10, -0.05, 0.20 } };
    Machine spare{ "F-0044",
                   robots::follower::hardware(),
                   { 0.05, 0.05, -0.10, 0.20, 0.00, 0.10 } };
    robotik::Calibration const of_hand = calibrate(hand);
    robotik::Calibration const of_worker = calibrate(worker);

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
    std::cout << "Calibrations exchanged\n  "
              << (exchanged ? "accepted" : exchanged.error()) << '\n';
    bool right = check("the cell did not start", !exchanged);

    // Step 3: the right files. The follower starts where it is.
    robotik::require(leads.setCalibration(of_hand));
    robotik::require(follows.setCalibration(of_worker));
    robotik::require(cell.activate());
    hand.turn(PAN, 0.4_rad);
    hand.turn(LIFT, -0.3_rad);
    bool const works = work(cell, leader, follower, 100) ==
                       robotik::RobotRuntime::StepStatus::OK;
    std::cout << "Work: the leader is at " << leader.posture().shoulder_pan
              << ", the follower really at " << worker.angle(PAN) << '\n';
    right = check("the follower copies the leader",
                  works &&
                      robotik::isNear(
                          worker.angle(PAN), hand.angle(PAN), 0.01_rad) &&
                      robotik::isNear(
                          worker.angle(LIFT), hand.angle(LIFT), 0.01_rad)) &&
            right;

    // Step 4: the cable of the follower is out. Its arm is lost, and the program
    // says it. The leader still gives its measures.
    second.machine = nullptr;
    hand.turn(PAN, -0.2_rad);
    bool const lost = work(cell, leader, follower, 20) ==
                      robotik::RobotRuntime::StepStatus::UNHEALTHY;
    print("The cable of the follower is out", cell);
    right = check("the leader is still measured",
                  lost && robotik::isNear(leader.shoulder_pan().position(),
                                          -0.2_rad,
                                          0.01_rad)) &&
            right;

    // Step 5: meanwhile, a person moves the follower. Then the cable is back. The
    // targets of `work` do not go out: the arm stays where the hand put it, and
    // does not go back to where it was before the loss.
    worker.turn(PAN, 1.0_rad);
    second.machine = &worker;
    bool const waits = work(cell, leader, follower, 50) ==
                       robotik::RobotRuntime::StepStatus::UNHEALTHY;
    print("The cable is back", cell);
    right = check("the follower waits where the hand put it",
                  waits &&
                      robotik::isNear(worker.angle(PAN), 1.0_rad, 0.001_rad)) &&
            right;

    // Step 6: the person takes the spare arm in place of this one, and presses the
    // button. The calibration of the program is not for this machine.
    spare.turn(PAN, 0.5_rad);
    second.machine = &spare;
    robotik::Result<void> const replaced = cell.acknowledge();
    std::cout << "Another machine\n  "
              << (replaced ? "accepted" : replaced.error()) << '\n';
    work(cell, leader, follower, 50);
    right = check("the other machine does not move",
                  !replaced &&
                      robotik::isNear(spare.angle(PAN), 0.5_rad, 0.001_rad)) &&
            right;

    // Step 7: the right arm again, and the button again. The first period moves
    // nothing: the old target is forgotten.
    second.machine = &worker;
    robotik::require(cell.acknowledge());
    bool const back =
        cell.step(0.01_s) == robotik::RobotRuntime::StepStatus::OK;
    print("The right machine, acknowledged", cell);
    right =
        check("the follower obeys, and did not jump",
              back && robotik::isNear(worker.angle(PAN), 1.0_rad, 0.001_rad)) &&
        right;

    // Step 8: the work again. The follower is 1.2 rad away from the leader, and
    // goes there: the person must know it before the button. Your program can
    // wait until the two arms have the same posture.
    bool const resumed = work(cell, leader, follower, 150) ==
                         robotik::RobotRuntime::StepStatus::OK;
    std::cout << "Work again: the leader is at "
              << leader.posture().shoulder_pan << ", the follower really at "
              << worker.angle(PAN) << '\n';
    right = check("the follower copies the leader again",
                  resumed &&
                      robotik::isNear(worker.angle(PAN), -0.2_rad, 0.01_rad)) &&
            right;
    return right ? EXIT_SUCCESS : EXIT_FAILURE;
}

// -----------------------------------------------------------------------------
int main()
{
    return lesson::run(example);
}
