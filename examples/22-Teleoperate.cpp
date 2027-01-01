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

#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>

using namespace robotik::literals;

//! Number of joints of the arm, the gripper included.
static constexpr std::size_t COUNT = 6U;
//! Turns of the motor for one turn of the joint, from the base to the gripper.
using Ratios = std::array<double, COUNT>;
static constexpr Ratios LEADER{ 191.0, 345.0, 191.0, 147.0, 147.0, 147.0 };
static constexpr Ratios FOLLOWER{ 345.0, 345.0, 345.0, 345.0, 345.0, 345.0 };
//! Names of the joints in the model below.
static constexpr std::array<char const*, COUNT> NAMES{
    "shoulder_pan", "shoulder_lift", "elbow_flex",
    "wrist_flex",   "wrist_roll",    "gripper"
};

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

    //! @param p_ratios Gearbox of each motor, in the order of NAMES.
    explicit GearedServos(Ratios const& p_ratios) : m_ratios(p_ratios) {}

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
            m_axes[i] = p_io.requireRevolute(NAMES[i]);
        }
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
            double const ratio = m_ratios[i];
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
            p_io.measureJoint(m_axes[i],
                              robotik::Radians(m_rotor[i] / m_ratios[i]),
                              robotik::AngularVelocity(m_speed[i] / m_ratios[i]));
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
    Ratios m_ratios;                       //!< Gearbox of each motor, as NAMES.
    std::array<double, COUNT> m_rotor{};   //!< Angle of each rotor (rad).
    std::array<double, COUNT> m_speed{};   //!< Speed of each rotor (rad/s).
    double m_hand = 0.0;                   //!< Torque of the hand (N.m).
};

// -----------------------------------------------------------------------------
//! @return The model of the arm: a chain of six joints that turn.
static robotik::Urdf model()
{
    std::string text = "<robot name=\"so101\"><link name=\"base\"/>";
    std::string parent = "base";
    for (std::string const name : NAMES)
    {
        std::string const link = name + "_link";
        text += "<link name=\"" + link + "\"/><joint name=\"" + name +
                "\" type=\"revolute\"><parent link=\"" + parent +
                "\"/><child link=\"" + link +
                "\"/><origin xyz=\"0 0 0.1\"/><axis xyz=\"0 1 0\"/>"
                "<limit lower=\"-3\" upper=\"3\" velocity=\"6\" effort=\"3\"/>"
                "</joint>";
        parent = link;
    }
    return robotik::Urdf{ text + "</robot>" };
}

// ****************************************************************************
//! An arm of the cell, its joints, and its motors.
// ****************************************************************************
struct Arm
{
    robotik::JointSet& joints;                      //!< Commands and measures.
    std::array<robotik::Revolute, COUNT> axes{};    //!< Handles, in the order of
                                                    //!< NAMES.
    GearedServos& servos;                           //!< To push it by hand.
};

// -----------------------------------------------------------------------------
//! Adds an arm to the cell, before the cell starts.
static Arm addArm(robotik::RoboticCell& p_cell,
                  std::string const& p_name,
                  Ratios const& p_ratios)
{
    robotik::RobotRuntime& robot = p_cell.addRobot(p_name, model());
    std::unique_ptr<GearedServos> servos =
        std::make_unique<GearedServos>(p_ratios);
    Arm arm{ robot.robot().joints(), {}, *servos };
    robot.connect(std::move(servos));
    // The handles are found by name: two arms of two makers can have the same
    // joints in another order.
    for (std::size_t i = 0; i < COUNT; ++i)
    {
        arm.axes[i] = arm.joints.requireRevolute(NAMES[i]);
    }
    return arm;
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
static double turnedByHand(Ratios const& p_ratios)
{
    robotik::RoboticCell cell;
    Arm arm = addArm(cell, "arm", p_ratios);
    robotik::require(cell.activate());
    for (robotik::Revolute const axis : arm.axes)
    {
        arm.joints.release(axis);
    }
    arm.servos.push(robotik::Torque(0.03));
    for (int tick = 0; tick < 50; ++tick)
    {
        step(cell);
    }
    return arm.joints.position(arm.axes[4]).value();
}

// -----------------------------------------------------------------------------
int main()
{
    try
    {
        // Step 1: why two sets of gears? Push two arms with the same hand.
        double const light = turnedByHand(LEADER);
        double const heavy = turnedByHand(FOLLOWER);
        std::cout << "Same push on the wrist: " << light << " rad with 1/147, "
                  << heavy << " rad with 1/345\n";

        // Step 2: one cell with the two arms. They share the clock: an angle read
        // and its copy belong to the same step.
        robotik::RoboticCell cell;
        Arm leader = addArm(cell, "leader", LEADER);
        Arm follower = addArm(cell, "follower", FOLLOWER);
        robotik::require(cell.activate());

        // Step 3: the leader has no power. A released joint is free.
        for (robotik::Revolute const axis : leader.axes)
        {
            leader.joints.release(axis);
        }

        // Step 4: the hand pushes to one side for 1 s, then back with half of the
        // force. It then leaves the arm, and the follower finishes its movement.
        double worst = 0.0;
        for (int tick = 0; tick < 400; ++tick)
        {
            double const time = 0.01 * tick;
            double const force = time < 1.0 ? 0.03 : 0.015;
            double const torque =
                time < 2.0 ? force * std::sin(std::numbers::pi * time) : 0.0;
            leader.servos.push(robotik::Torque(torque));

            // The teleoperation is this loop: read an angle, give it as a target.
            // No ratio here. With names in place of handles, the program would
            // make twelve searches at each step.
            for (std::size_t i = 0; i < COUNT; ++i)
            {
                robotik::Radians const angle =
                    leader.joints.position(leader.axes[i]);
                follower.joints.moveTo(follower.axes[i], angle);
                double const late =
                    (angle - follower.joints.position(follower.axes[i])).value();
                worst = std::max(worst, std::abs(late));
            }
            step(cell);
        }

        // Step 5: compare the two arms at the end.
        bool copied = true;
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            double const wanted = leader.joints.position(leader.axes[i]).value();
            double const reached =
                follower.joints.position(follower.axes[i]).value();
            std::cout << NAMES[i] << ": leader " << wanted << " rad (1/"
                      << LEADER[i] << "), follower " << reached << " rad (1/"
                      << FOLLOWER[i] << ")\n";
            copied = copied && std::abs(wanted - reached) <= 0.02;
        }
        bool const moved =
            std::abs(leader.joints.position(leader.axes[4]).value()) > 0.1;
        std::cout << "Largest delay of the follower: " << worst << " rad\n";
        return light > 2.0 * heavy && moved && copied ? EXIT_SUCCESS
                                                     : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
