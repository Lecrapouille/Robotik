// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedServos.hpp
//! Six servomotors with their gearboxes, calculated in place of a bus.
//!
//! Lesson 22 uses them to show what a hand feels through a gearbox. Read this
//! file to write a driver that works with the angle of the rotor.
// ****************************************************************************

#pragma once

#include "So101.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Hardware.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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

    std::array<robotik::Revolute, so101::COUNT>
        m_axes{}; //!< Joint of each motor.
    std::vector<robotik::HardwareProfile::Motor> m_motors; //!< As the profile.
    std::array<double, so101::COUNT> m_rotor{}; //!< Angle of each rotor (rad).
    std::array<double, so101::COUNT>
        m_speed{};       //!< Speed of each rotor (rad/s).
    double m_hand = 0.0; //!< Torque of the hand (N.m).
};
