// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotBackend.hpp
//! Connects one robot to its simulated motors or its real motor driver.
//!
//! The robot writes commands (targets, efforts) and reads measurements. The
//! backend sits between them and the motors, and sees only a
//! @ref robotik::RobotIo of the robot: it does not depend on the Robot layer. Swapping it is how the same
//! skills run in simulation and on a real robot (see doc/reference/glossary.md:
//! "Backend"). What only a simulator can do (cast rays, read contacts, weld a
//! body) is not here: see @ref robotik::PhysicsWorld.
//!
//! @par Contract
//! - Calls: RobotRuntime calls @c attach once, @c reset at the start of each
//! run, and @c step at each control interval.
//! - Simulation time: @c step(dt) advances the physics by dt before returning.
//! - Hardware time: @c step sends the latest commands and reads motor
//! positions. @c time() gives the measurement time. A late call still performs
//! one update; it does not repeat updates to catch up. The robot clock follows
//! that time.
//! - Errors: report a connection failure, motor fault or emergency stop through
//! @c getHealth(). Do not throw from @c step. The runtime makes devices safe
//! and marks their resources unavailable. Skills and trees then receive the
//! fault; see @ref robotik::Faults.
//! - Safety: the driver and robot controller enforce hardware limits and the
//! emergency stop. A skill can request a stop, but must never be the system
//! that protects people.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Hal/RobotIo.hpp"

#include <optional>
#include <string>

namespace robotik
{

// ****************************************************************************
//! Hardware abstraction layer of one robot (see the file comment).
//!
//! A <em>backend</em> is a thin adapter around an external library or a
//! driver. Skills never see it: they command the joints and the actuators
//! of the robot; the backend reads those commands through a @ref RobotIo
//! and writes what it measures at each @ref step. Kinematics (FK/IK) are not a
//! backend concern: every robot owns a @ref Kinematics for that.
//!
//! Implementations:
//! @li @ref MujocoBackend — rigid-body dynamics with contacts (simulation);
//!     it is also the @ref PhysicsWorld of its world;
//! @li a kinematic model — joints follow their commands (fast tests, RL);
//! @li a hardware driver — writes the commands to the motor controllers and
//!     reads the encoders; its sensors get their data from the devices.
//!
//! @code
//! class PerfectJoints final : public robotik::RobotBackend
//! {
//! public:
//!     void attach(robotik::RobotIo&) override {}
//!     void reset(robotik::RobotIo&) override {}
//!     void step(robotik::RobotIo& p_robot, robotik::Seconds) override
//!     {
//!         // the revolute joints reach their position targets at once
//!         for (robotik::JointId id = 0; id < p_robot.countJoints(); ++id)
//!             if (!p_robot.isPrismatic(id))
//!                 p_robot.measureJoint(robotik::Revolute{ id },
//!                                      robotik::Radians(p_robot.getTarget(id)),
//!                                      robotik::AngularVelocity(0.0));
//!     }
//! };
//! runtime.connect(std::make_unique<PerfectJoints>());
//! @endcode
// ****************************************************************************
class RobotBackend
{
public:

    // ************************************************************************
    //! Whether the backend can drive the robot now.
    //!
    //! A simulator is always healthy. A driver says when the link to the
    //! robot is lost, a drive is in fault, or the emergency stop is pressed.
    //!
    //! @code
    //! Health getHealth() const override
    //! {
    //!     return m_bus.alive() ? Health{} : Health{ false, "EtherCAT link lost" };
    //! }
    //! @endcode
    // ************************************************************************
    struct Health
    {
        //! True when the commands reach the motors and the readings are
        //! fresh.
        bool ok = true;
        //! Why not, in words for the operator ("EtherCAT link lost").
        std::string why;
    };

    virtual ~RobotBackend() = default;

    // -------------------------------------------------------------------------
    //! Binds the backend to the joints, actuators and sensors of a robot.
    //! Called once by @c RobotRuntime::connect.
    //! @param p_robot Robot to drive.
    // -------------------------------------------------------------------------
    virtual void attach(RobotIo& p_robot) = 0;

    // -------------------------------------------------------------------------
    //! Puts the backend at rest on the current joint positions and base pose.
    //! @param p_robot Robot to drive.
    // -------------------------------------------------------------------------
    virtual void reset(RobotIo& p_robot) = 0;

    // -------------------------------------------------------------------------
    //! Applies the joint commands for one step, then writes the measured
    //! joints (@ref RobotIo::measureJoint) and base
    //! (@ref RobotIo::measureBase). Never throws for a problem of the
    //! robot: say it with @ref getHealth.
    //! @param p_robot Robot to drive.
    //! @param p_dt Duration of the step (simulation), or the control period
    //!   asked (hardware).
    // -------------------------------------------------------------------------
    virtual void step(RobotIo& p_robot, Seconds p_dt) = 0;

    // -------------------------------------------------------------------------
    //! Return the clock time after the last step. A simulator reports the time
    //! reached by its physics. A hardware driver reports its last measurement
    //! time. Use the robot clock if it has one. Otherwise use @c
    //! std::chrono::steady_clock when the reading arrives; this clock never
    //! moves backwards.
    //! @return The time, or nothing: the robot then adds the @c dt of each
    //!   step to its clock.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::optional<Seconds> time() const
    {
        return std::nullopt;
    }

    // -------------------------------------------------------------------------
    //! @return Whether the backend drives the robot now (see @ref Health).
    //!   Read by the runtime after each @ref step.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Health getHealth() const
    {
        return {};
    }
};

} // namespace robotik
