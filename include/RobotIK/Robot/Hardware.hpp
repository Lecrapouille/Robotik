// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Hardware.hpp
//! What the motors of a robot are, and what its program asks of the machine
//! before it gives it power.
//!
//! A joint is not a motor. Between them there is a gearbox, and a motor may be
//! mounted the other way round. The URDF says nothing of this, and a driver that
//! has these numbers in its code is written again for each robot. The profile
//! keeps them as data, beside the model.
//!
//! @par Contract
//! - Promises: plain data. @ref robotik::RobotRuntime::activate refuses a real
//!   machine that does not have what the profile requires.
//! - Expects: the names of the joints are those of the model.
//! - Errors: @ref robotik::configure refuses a profile that does not fit the
//!   robot.
//! - Real time: @ref robotik::toMotor and @ref robotik::toJoint may be in the
//!   control cycle. To find a motor by the name of its joint may not.
// ****************************************************************************

#pragma once

#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! The hardware of one kind of robot.
//!
//! When: a real robot. A simulator has no motor to number, and no machine to
//! recognize: it ignores the profile.
//!
//! In a world or a robot file:
//! @code
//! hardware:
//!   revision: B
//!   require: [serial, calibration]
//!   motors:
//!     shoulder: { id: 1, ratio: 345.0 }
//!     elbow: { id: 2, ratio: 191.0, reversed: true }
//! @endcode
//! @c robotik-gen writes it in the program (doc/guides/compile-a-robot.md).
//!
//! Limits: what is different between two machines of one kind is not here: the
//! errors of the encoders are in the @ref Calibration.
// ****************************************************************************
struct HardwareProfile
{
    //! The motor of one joint.
    struct Motor
    {
        std::string joint;  //!< Joint that it moves.
        int id = 0;         //!< Its number on the bus.
        double ratio = 1.0; //!< Turns of the motor for one turn of the joint.
        bool reversed = false; //!< It turns against the axis of the joint.
    };

    //! The motors, in the order of the file.
    std::vector<Motor> motors{};
    //! Revision of the mechanics, as the machine gives it
    //! (@ref RobotBackend::Identity); empty: any.
    std::string revision{};
    //! The machine must give its number. Without it, nobody sees that a robot was
    //! replaced.
    bool needs_serial = false;
    //! The program must give a @ref Calibration. With @ref needs_serial, it must
    //! be the one of this machine: a calibration without a serial number is
    //! refused.
    bool needs_calibration = false;
    //! The driver must say which motors answer
    //! (@c RobotBackend::Identity::motors): one that is missing stops the start.
    //! Without it, they are compared when the driver says them.
    bool needs_motors = false;
};

// ----------------------------------------------------------------------------
//! From the joint to its motor: a position or a speed.
//! @code
//! bus.send(motor.id, robotik::toMotor(motor, robotik::Radians(p_io.target(id))));
//! @endcode
//! @param p_motor The motor.
//! @param p_joint Position or speed of the joint.
//! @return The same for the shaft of the motor.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] constexpr Quantity toMotor(HardwareProfile::Motor const& p_motor,
                                         Quantity p_joint) noexcept
{
    return Quantity(p_joint.value() *
                    (p_motor.reversed ? -p_motor.ratio : p_motor.ratio));
}

// ----------------------------------------------------------------------------
//! From the motor to its joint: the reverse of @ref toMotor.
// ----------------------------------------------------------------------------
template <class Quantity>
[[nodiscard]] constexpr Quantity toJoint(HardwareProfile::Motor const& p_motor,
                                         Quantity p_motor_value) noexcept
{
    return Quantity(p_motor_value.value() /
                    (p_motor.reversed ? -p_motor.ratio : p_motor.ratio));
}

} // namespace robotik
