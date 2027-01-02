// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SimulatedBus.hpp
//! An SO-101 that exists without the program, its cable and its driver.
//!
//! Lesson 29 unplugs the cable, exchanges the machines and moves them by hand. The
//! driver is written as for a real bus: it says which machine and which motors
//! answer, and that the cable is out. Only the machine is invented.
// ****************************************************************************

#pragma once

#include "So101.hpp"

#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Hal/RobotIo.hpp"
#include "RobotIK/Robot/Calibration.hpp"
#include "RobotIK/Robot/Hardware.hpp"
#include "RobotIK/Robot/RoboticCell.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>

// ****************************************************************************
//! An arm that exists without the program. Its encoders are on the motors,
//! before the gearboxes, and each one was mounted with an error.
// ****************************************************************************
struct Machine
{
    std::string serial;                //!< Number on its plate.
    robotik::HardwareProfile hardware; //!< Its motors and its gearboxes.
    std::array<double, so101::COUNT>
        errors; //!< Of the encoders, at the joint (rad).
    std::array<double, so101::COUNT> rotors{}; //!< Read by the encoders (rad).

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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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
        if (m_cable.machine == nullptr)
        {
            return {};
        }
        Identity found{ "", m_cable.machine->serial };
        for (robotik::HardwareProfile::Motor const& motor :
             m_cable.machine->hardware.motors)
        {
            found.motors.push_back({ motor.id, motor.ratio });
        }
        return found;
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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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
        for (std::size_t i = 0; i < so101::COUNT; ++i)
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
    std::array<robotik::Revolute, so101::COUNT>
        m_axes{}; //!< Joint of each motor.
};

// -----------------------------------------------------------------------------
//! In the workshop (lesson 28): a person puts the arm at zero with its marks,
//! and what the encoders read is their error.
//! The profile is not given to this robot: it asks for a calibration, and this
//! function makes it.
//! @param p_machine The arm.
//! @param p_urdf Its model.
//! @return Its calibration.
[[nodiscard]] inline robotik::Calibration calibrate(Machine& p_machine,
                                                    char const* p_urdf)
{
    for (std::size_t i = 0; i < so101::COUNT; ++i)
    {
        p_machine.turn(i, robotik::Radians(0.0));
    }
    Cable cable{ &p_machine };
    robotik::RoboticCell workshop;
    robotik::RobotRuntime& arm =
        workshop.addRobot("arm", robotik::Urdf{ p_urdf });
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
