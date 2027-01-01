// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 22-Teleoperate.cpp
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

#include "robots/Follower.hpp"
#include "robots/Leader.hpp"

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include "Lesson.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace robotik::literals;

//! Number of joints of the arm, the gripper included.
static constexpr std::size_t COUNT = 6U;
//! The joints of an arm, from the base to the gripper.
using Axes = std::array<robotik::Axis<robotik::Radians>, COUNT>;

// ****************************************************************************
//! Six simulated servomotors with their gearboxes. A real driver has the same
//! four methods: it talks to the bus of the motors in place of the calculation.
//!
//! It works with the angle of the rotor, as an encoder on the motor does. Some
//! servomotors already give the angle after the gearbox: then do not divide by
//! the ratio a second time.
// ****************************************************************************
class GearedServos final: public robotik::RobotBackend
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_hardware The motors: the joint and the gearbox of each one. They
    //!   come from robots/worlds/so101.world.yaml.
    explicit GearedServos(robotik::HardwareProfile const& p_hardware)
        : m_motors(p_hardware.motors)
    {
    }

    // -----------------------------------------------------------------------------
    //! The torque of a hand on each joint, until the next call.
    void push(robotik::Torque p_torque)
    {
        m_hand = p_torque.value();
    }

    // -----------------------------------------------------------------------------
    // Finds the joint of each motor, by its name. The robot orders its joints as
    // it wants: the third motor of the bus may not move the third joint.
    void attach(robotik::RobotIo& p_io) override
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            m_axes[i] = p_io.requireRevolute(m_motors.at(i).joint);
        }
    }

    // -----------------------------------------------------------------------------
    // No real machine moves here. The profile of this robot asks for a serial
    // number and a calibration, which a simulation does not have: see lesson 26.
    [[nodiscard]] bool isSimulated() const noexcept override
    {
        return true;
    }

    // -----------------------------------------------------------------------------
    void reset(robotik::RobotIo&) override
    {
        m_rotor.fill(0.0);
        m_speed.fill(0.0);
    }

    // -----------------------------------------------------------------------------
    // Sends the commands, then lets the motors turn during the period.
    void write(robotik::RobotIo& p_io, robotik::Seconds p_dt) noexcept override
    {
        double const dt = p_dt.value();
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            robotik::JointId const id = m_axes[i].id();
            double const ratio = m_motors[i].ratio;
            // From the joint to the motor: the angle is multiplied by the ratio,
            // the torque and the inertia of the joint are divided.
            double torque = m_hand / ratio;
            if (robotik::isPositionMode(p_io.mode(id)))
            {
                double const error = p_io.target(id) * ratio - m_rotor[i];
                torque += std::clamp(
                    KP * error - KD * m_speed[i], -MAX_TORQUE, MAX_TORQUE);
            }
            // A released joint has no motor torque: only the hand and friction.
            double const inertia = ROTOR + LINK / (ratio * ratio);
            double const friction = FRICTION * m_speed[i];
            m_speed[i] += (torque - friction) / inertia * dt;
            m_rotor[i] += m_speed[i] * dt;
        }
    }

    // -----------------------------------------------------------------------------
    // Gives the measures, in the unit of the joint.
    void read(robotik::RobotIo& p_io) noexcept override
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            p_io.measureJoint(
                m_axes[i],
                robotik::Radians(m_rotor[i] / m_motors[i].ratio),
                robotik::AngularVelocity(m_speed[i] / m_motors[i].ratio));
        }
    }

private:

    static constexpr double ROTOR = 2.0e-7;    //!< Inertia of a rotor (kg.m²).
    static constexpr double LINK = 2.0e-3;     //!< Inertia of a part (kg.m²).
    static constexpr double FRICTION = 1.0e-6; //!< Of a rotor (N.m.s/rad).
    static constexpr double KP = 8.0e-5;       //!< Position loop (N.m/rad).
    static constexpr double KD = 4.0e-6;       //!< Its damping (N.m.s/rad).
    static constexpr double MAX_TORQUE = 6.0e-3; //!< Of the motor (N.m).

    std::array<robotik::Revolute, COUNT> m_axes{}; //!< Joint of each motor.
    std::vector<robotik::HardwareProfile::Motor> m_motors; //!< As the profile.
    std::array<double, COUNT> m_rotor{}; //!< Angle of each rotor (rad).
    std::array<double, COUNT> m_speed{}; //!< Speed of each rotor (rad/s).
    double m_hand = 0.0;                 //!< Torque of the hand (N.m).
};

// -----------------------------------------------------------------------------
//! @return The joints of an arm, for the loops of this lesson. The two arms have
//!   two classes, one per file of the build, with the same names.
template <class View>
static Axes axesOf(View const& p_arm)
{
    return { p_arm.shoulder_pan(), p_arm.shoulder_lift(), p_arm.elbow_flex(),
             p_arm.wrist_flex(),   p_arm.wrist_roll(),    p_arm.gripper() };
}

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
    Axes const from = axesOf(leader);
    Axes const to = axesOf(follower);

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
        for (std::size_t i = 0; i < COUNT; ++i)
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
    for (std::size_t i = 0; i < COUNT; ++i)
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
