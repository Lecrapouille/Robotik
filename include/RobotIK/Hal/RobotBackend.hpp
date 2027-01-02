// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotBackend.hpp
//! Connects the joints of one robot to a simulator or to the driver of its
//! real motors.
//!
//! The robot writes joint commands (targets, efforts) and reads the joint
//! measurements (encoders, and the base of a robot that walks or rolls). The
//! other sensors have their own plug (@ref robotik::SensorSource,
//! @ref robotik::FrameSource); see doc/architecture/07-backends.md. The
//! backend sits between them and the motors, and sees only a
//! @ref robotik::RobotIo of the robot: it does not depend on the Robot layer. Swapping it is how the same
//! skills run in simulation and on a real robot (see doc/reference/glossary.md:
//! "Backend"). What only a simulator can do (cast rays, read contacts, weld a
//! body) is not here: see @ref robotik::PhysicsWorld.
//!
//! @par Contract
//! - Calls: RobotRuntime calls @c attach once, @c reset at the start of each
//! run, @c activate when the program starts the robot, then at each control
//! period @c write (the commands go out) and @c read (the measures come
//! in), and @c deactivate when the program stops it. Between the two, a simulator advances its
//! physics once for every robot it holds (@ref robotik::PhysicsWorld::advance).
//! - Hardware time: @c write sends the latest commands, @c read takes the
//! last motor positions. @c time() gives the measurement time. A late call
//! still performs one update; it does not repeat updates to catch up. The
//! robot clock follows that time.
//! - Errors: report a connection failure or an emergency stop through
//! @c health(), and one motor in fault through @ref robotik::RobotIo::measureFault. @c write, @c read, @c time and @c health are @c noexcept:
//! an exception there would stop the program (@c std::terminate). The runtime makes devices safe
//! and marks their resources unavailable. Skills and trees then receive the
//! fault; see @ref robotik::Faults.
//! - Real time: @c write, @c read, @c time and @c health run at every
//! control period, after @c RobotRuntime::activate. They must not allocate
//! memory, search a joint by its name, wait on a lock or throw: find the
//! handles and reserve the buffers in @c attach, which runs while the
//! runtime is still configured (doc/architecture/14-the-real-time-core.md).
//! - Safety: the driver and robot controller enforce hardware limits and the
//! emergency stop. A skill can request a stop, but must never be the system
//! that protects people.
//! - Start and stop: @c activate powers the drives (it may wait for the
//! hardware; a refusal leaves the runtime not active). Before it, while the
//! drives have no power, the runtime calls @c read: open the bus in @c attach,
//! and give the real position of every joint from the first call. So the targets
//! that @c activate sees are the positions measured. The runtime calls @c read
//! again after @c activate, because an arm can move a little when its brakes
//! open, then comes the first @c write. After a lost link, the
//! driver sends no target before a @c read that says @c ok. @c deactivate gets
//! the safe state the actuators wrote and stops the drives. A simulator
//! keeps the defaults, which do nothing.
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/Measurements.hpp"
#include "RobotIK/Hal/RobotIo.hpp"

#include <optional>
#include <string>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Hardware abstraction layer of one robot (see the file comment).
//!
//! A <em>backend</em> is a thin adapter around an external library or a
//! driver. Skills never see it: they command the joints and the actuators
//! of the robot; the backend sends those commands with @ref write and gives
//! back what it measures with @ref read, through a @ref RobotIo. Kinematics
//! (FK/IK) are not a backend concern: every robot owns a @ref Kinematics for
//! that.
//!
//! Why two calls rather than one step: on hardware, a read and a write are
//! two bus exchanges; in a simulator, the physics of every robot moves
//! between them, once. The joint loops (@ref RobotIo::control) run where the
//! backend needs them: in each physics substep in MuJoCo, in @ref write for
//! a driver that sends efforts, nowhere for a driver that sends positions.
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
//!     void write(robotik::RobotIo&, robotik::Seconds) noexcept override {}
//!     void read(robotik::RobotIo& p_robot) noexcept override
//!     {
//!         p_robot.followPositionTargets(); // they are there at once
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
    //! robot is lost or the emergency stop is pressed: every actuator stops.
    //! For one motor in fault, use @ref RobotIo::measureFault: only its
    //! actuator stops.
    //!
    //! Why @ref why is a pointer, not a string: the runtime copies the
    //! health at every period, also while the link is lost. A copy of a
    //! pointer never allocates; a copy of a long @c std::string would, at
    //! each period of a failure. The backend owns the text: a string
    //! literal, or text it keeps as long as it lives.
    //!
    //! @code
    //! Health health() const noexcept override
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
        //! Why not, in words for the operator ("EtherCAT link lost"): never
        //! null, empty when @ref ok. The text belongs to the backend and
        //! lives as long as it (a string literal is best).
        char const* why = "";
    };

    // ************************************************************************
    //! Which machine is at the end of the cable.
    // ************************************************************************
    struct Identity
    {
        //! A motor that answers on the bus.
        struct Motor
        {
            int id = 0;         //!< Its number.
            double ratio = 0.0; //!< Of its gearbox; 0 when it cannot say.
        };

        //! Model that the machine says it is, as @c <robot name="..."> of the
        //! URDF; empty when it cannot say.
        std::string model;
        //! Its own number; empty when it has none.
        std::string serial;
        //! Revision of its mechanics; empty when it cannot say.
        std::string revision{};
        //! The motors that answer now; empty when the driver did not look.
        std::vector<Motor> motors{};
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
    //! Says that no real machine moves. A real robot is never thrown to a
    //! posture, and a person agrees before it moves again after a lost link
    //! (@c RobotRuntime::isSimulated). The default is the prudent answer: a
    //! driver that forgets this method is treated as a real robot.
    //! @return True for a model that calculates the joints. A
    //!   @ref PhysicsWorld does not need to say it.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool isSimulated() const noexcept
    {
        return false;
    }

    // -------------------------------------------------------------------------
    //! Says which machine answers on the bus. The runtime asks before
    //! @ref activate, so before the drives have power, and refuses a robot that
    //! is not the one of the program or of the calibration. It asks again when a
    //! person agrees after a lost link: read the hardware each time, do not keep
    //! the first answer. It may wait for the hardware and must not throw. The
    //! default knows nothing.
    //! @return What the machine says; a field stays empty when it is not known.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Identity identity() const
    {
        return {};
    }

    // -------------------------------------------------------------------------
    //! Starts the drives (power, enable, release the brakes). Called by
    //! @c RobotRuntime::activate before the first step, not in the cycle: it
    //! may wait for the hardware. The targets in @p p_robot are the positions
    //! just measured (@ref read): the drives can hold them at once. The
    //! default does nothing (a simulator).
    //! @param p_robot Robot to drive.
    //! @return False when the robot cannot start: @ref health says why,
    //!   and the runtime stays not active (its steps move nothing).
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool activate(RobotIo& /*p_robot*/) noexcept
    {
        return true;
    }

    // -------------------------------------------------------------------------
    //! Stops the drives (brakes, disable). Called by
    //! @c RobotRuntime::deactivate after the actuators wrote their safe state
    //! into @p p_robot (modes, targets): a driver sends it, then stops. The
    //! default does nothing (a simulator).
    //! @param p_robot Robot to drive.
    // -------------------------------------------------------------------------
    virtual void deactivate(RobotIo& /*p_robot*/) noexcept {}

    // -------------------------------------------------------------------------
    //! Sends the joint commands for one control period: the targets, or the
    //! efforts of @ref RobotIo::control. A kinematic model may move its
    //! joints here. Never throws for a problem of the robot: say it with
    //! @ref health.
    //! @param p_robot Robot to drive.
    //! @param p_dt Duration of the period (simulation), or the control
    //!   period asked (hardware).
    // -------------------------------------------------------------------------
    virtual void write(RobotIo& p_robot, Seconds p_dt) noexcept = 0;

    // -------------------------------------------------------------------------
    //! Called in place of @ref write while the runtime has no target that it may
    //! send: a lost link is back and its position is not read yet or not
    //! valid, or another machine answers. The targets in @p p_robot are old
    //! ones: do not read them.
    //!
    //! What to do depends on the drive and on the mechanics: brake, hold with
    //! the loop of the drive, or cut the power. The default does nothing: the
    //! drive then reacts as when nobody talks to it (its watchdog).
    //! @param p_robot Robot to drive.
    //! @param p_dt Duration of the period.
    // -------------------------------------------------------------------------
    virtual void standBy(RobotIo& /*p_robot*/, Seconds /*p_dt*/) noexcept {}

    // -------------------------------------------------------------------------
    //! Writes what the robot measures after the period: the joints
    //! (@ref RobotIo::measureJoint), the motors in fault
    //! (@ref RobotIo::measureFault) and the base (@ref RobotIo::measureBase).
    //! A simulator that measured during its physics step may do nothing.
    //! Never throws for a problem of the robot: say it with @ref health.
    //! @param p_robot Robot to drive.
    // -------------------------------------------------------------------------
    virtual void read(RobotIo& p_robot) noexcept = 0;

    // -------------------------------------------------------------------------
    //! Return the clock time after the last @ref read. A simulator reports the time
    //! reached by its physics. A hardware driver reports its last measurement
    //! time. Use the robot clock if it has one. Otherwise use @c
    //! std::chrono::steady_clock when the reading arrives; this clock never
    //! moves backwards.
    //! @return The time, or nothing: the robot then adds the @c dt of each
    //!   step to its clock.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::optional<Seconds> time() const noexcept
    {
        return std::nullopt;
    }

    // -------------------------------------------------------------------------
    //! @return Whether the backend drives the robot now (see @ref Health).
    //!   Read by the runtime after each @ref read.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Health health() const noexcept
    {
        return {};
    }
};

} // namespace robotik
