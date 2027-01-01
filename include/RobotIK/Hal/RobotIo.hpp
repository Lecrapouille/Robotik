// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RobotIo.hpp
//! Gives a backend (a simulator or a motor driver) the joint commands and
//! the storage for the joint measurements.
//!
//! A backend (MuJoCo, a kinematic model, a driver of real motors) sits
//! between the commands of the robot and the motors. It does not need the
//! whole robot: only the joint names, their commands, and where to write the
//! measured positions and the base. This view is that much, so a backend
//! does not depend on the Robot layer, and a driver for real hardware has a
//! small surface to work against.
//!
//! This object refers directly to the joint arrays. Physics calculations read
//! and write these arrays at each small step. An access uses an array index
//! without a virtual function call.
//!
//! @par Contract
//! - Promises: the runtime of the robot makes it on its arrays; the joints
//!   keep their @ref robotik::JointId for the life of the robot.
//! - Expects: the backend reads the commands in @ref robotik::RobotBackend::write
//!   and writes the measures in @ref robotik::RobotBackend::read; it keeps
//!   the reference only between @ref robotik::RobotBackend::attach and the
//!   end of the robot.
//! - Errors: @ref robotik::RobotIo::requireRevolute and
//!   @ref robotik::RobotIo::requirePrismatic throw @c std::invalid_argument
//!   for a name written in the code that the robot does not have.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/JointTypes.hpp"
#include "RobotIK/Hal/Measurements.hpp"

#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! The joints and the base of one robot, as a backend reads and writes them.
//!
//! Why: the hardware abstraction layer must not depend on the robot class,
//! and a physics engine touches every joint at every sub-step. So this is a
//! view on the arrays the robot already has (one array per quantity,
//! indexed by @ref JointId), with plain inline accessors.
//!
//! Before a step, read the joint commands with @ref mode and @ref target.
//! @ref control can convert them to motor forces or torques, read with @ref
//! effort. After the step, write measurements with @ref measureJoint and
//! @ref measureBase. Values indexed by @ref JointId use radians or metres
//! according to the joint kind. Typed handles include the unit in their type.
//!
//! Guarantees: the runtime makes the view when the backend is connected and
//! keeps its arrays in place; after each backend call it takes the measured
//! base (the localization of the robot then decides what the skills read).
//!
//! Limits: no sensor here yet (cameras, IMU, force sensors read the
//! simulator through @ref PhysicsWorld); a driver of real sensors is future
//! work (ROADMAP.md, task 23.9).
//!
//! @code
//! void WheelBackend::write(robotik::RobotIo& p_robot, robotik::Seconds p_dt)
//! {
//!     robotik::Radians const angle(p_robot.position(m_wheel.id()) +
//!                                  p_robot.target(m_wheel.id()) * p_dt.value());
//!     p_robot.measureJoint(m_wheel, angle,
//!                          robotik::AngularVelocity(p_robot.target(m_wheel.id())));
//! }
//! @endcode
// ****************************************************************************
class RobotIo final
{
public:

    // ************************************************************************
    //! The arrays of the joints the view reads and writes, one entry per
    //! joint, all of the same size.
    //! @todo Replace double by SI units (rad, m, rad/s, m/s).
    // ************************************************************************
    struct Joints
    {
        std::span<std::string const> names; //!< Names in the URDF.
        std::span<JointType const> types;   //!< Kind of each joint.
        std::span<JointMode const> modes;   //!< How each command is read.
        std::span<double const> targets;    //!< Targets (position or speed).
        std::span<double const> efforts;    //!< Efforts of the last control.
        std::span<double> positions;        //!< Measured positions.
        std::span<double> velocities;       //!< Measured speeds.
        //! Mass matrix of the joints at this posture, row-major, joints x
        //! joints, SI units of each pair (kg·m², kg·m, kg): the feedforward
        //! of the track mode. Left at zero when the backend does not know it.
        std::span<double> mass_matrix;
        //! Effort that holds each joint against gravity, Coriolis and
        //! centrifugal effects (N·m or N); the joint loops add it. Zero
        //! when the backend does not compensate.
        std::span<double> biases;
        //! Why the motor of each joint is in fault; an empty text when it works.
        std::span<char const*> faults;
        //! Number that the handles of this robot carry (@ref JointHandle).
        std::uint32_t owner = 0U;
        //! Errors of the encoders (@c Calibration); empty: none.
        std::span<double const> offsets{};
        //! Set to 1 for each joint measured; empty: nobody asks.
        std::span<std::uint8_t> measured{};
    };

    //! The joint loops of the robot: efforts from the targets and the last
    //! measures, for a loop period.
    using Control = void (*)(void* p_owner, Seconds p_dt);

    // -------------------------------------------------------------------------
    //! @param p_joints The arrays of the joints; they must outlive the view.
    //! @param p_base The true base, read at a reset and written by
    //!   @ref measureBase.
    //! @param p_control Runs the joint loops; called with @p p_owner.
    //! @param p_owner What @p p_control works on (the robot).
    // -------------------------------------------------------------------------
    RobotIo(Joints p_joints,
            BaseState& p_base,
            Control p_control,
            void* p_owner) noexcept
        : m_joints(p_joints),
          m_base(&p_base),
          m_control(p_control),
          m_owner(p_owner)
    {
    }

    // -------------------------------------------------------------------------
    //! Runs the joint loops of the robot for @p p_dt: turns the targets and
    //! the last measures into efforts (PD in position mode, P in velocity
    //! mode). A physics engine calls it at each of its sub-steps.
    //! @param p_dt Time covered by this loop period.
    // -------------------------------------------------------------------------
    void control(Seconds p_dt)
    {
        m_control(m_owner, p_dt);
    }

    // -------------------------------------------------------------------------
    //! Writes the measured position and speed of a joint of any kind, for a
    //! loop over the joints. The numbers are in the unit of the joint, as @ref
    //! target and @ref position: rad and rad/s, or m and m/s.
    //! @param p_id Joint, below @ref countJoints.
    //! @param p_position Measured position.
    //! @param p_velocity Measured speed.
    // -------------------------------------------------------------------------
    void measureJoint(JointId p_id, double p_position, double p_velocity)
    {
        m_joints.positions[p_id] = p_position + offset(p_id);
        m_joints.velocities[p_id] = p_velocity;
        markMeasured(p_id);
    }

    // -------------------------------------------------------------------------
    //! Writes the measured position and speed of a revolute joint.
    //! @param p_joint Joint that turns.
    //! @param p_position Measured angle.
    //! @param p_velocity Measured turn rate.
    // -------------------------------------------------------------------------
    void measureJoint(Revolute p_joint,
                      Radians p_position,
                      AngularVelocity p_velocity)
    {
        measureJoint(idOf(p_joint), p_position.value(), p_velocity.value());
    }

    // -------------------------------------------------------------------------
    //! Writes the measured position and speed of a prismatic joint.
    //! @param p_joint Joint that slides.
    //! @param p_position Measured length.
    //! @param p_velocity Measured speed.
    // -------------------------------------------------------------------------
    void measureJoint(Prismatic p_joint,
                      Length p_position,
                      LinearVelocity p_velocity)
    {
        measureJoint(idOf(p_joint), p_position.value(), p_velocity.value());
    }

    // -------------------------------------------------------------------------
    //! Ideal position servos for kinematic test backends. Copy targets in
    //! native joint units (rad or m). Keep other positions and report zero
    //! speed, including for velocity commands. Never use on a motor driver.
    // -------------------------------------------------------------------------
    void followPositionTargets() noexcept
    {
        for (JointId id = 0; id < countJoints(); ++id)
        {
            if (isPositionMode(mode(id)))
            {
                m_joints.positions[id] = m_joints.targets[id];
            }
            m_joints.velocities[id] = 0.0;
            markMeasured(id);
        }
    }

    // -------------------------------------------------------------------------
    //! Writes one term of the mass matrix at this posture (rotors included):
    //! the effort on joint @p_row per unit of acceleration of joint @p_col.
    //! The track mode multiplies the matrix by the reference accelerations.
    //! A plain number: its unit depends on the two joints (kg·m², kg·m, kg).
    //! Write both (row, col) and (col, row).
    // -------------------------------------------------------------------------
    void measureMass(JointId p_row, JointId p_col, double p_value)
    {
        m_joints.mass_matrix[p_row * m_joints.names.size() + p_col] = p_value;
    }

    // -------------------------------------------------------------------------
    //! Writes the effort that holds a joint of any kind, in its unit (N.m or N),
    //! for a loop over the joints.
    // -------------------------------------------------------------------------
    void measureBias(JointId p_id, double p_effort)
    {
        m_joints.biases[p_id] = p_effort;
    }

    // -------------------------------------------------------------------------
    //! Writes the torque that holds a revolute joint against gravity,
    //! Coriolis and centrifugal effects; the joint loops add it.
    // -------------------------------------------------------------------------
    void measureBias(Revolute p_joint, Torque p_torque)
    {
        m_joints.biases[idOf(p_joint)] = p_torque.value();
    }

    // -------------------------------------------------------------------------
    //! Writes the force that holds a prismatic joint against gravity.
    // -------------------------------------------------------------------------
    void measureBias(Prismatic p_joint, Force p_force)
    {
        m_joints.biases[idOf(p_joint)] = p_force.value();
    }

    // -------------------------------------------------------------------------
    //! Says that the motor of a joint is in fault, or works again. The runtime
    //! then fails the actuator of this joint alone: the arm stops, the wheels
    //! still work. For a problem of the whole robot (the link, the emergency
    //! stop), use @ref RobotBackend::health.
    //!
    //! The fault stays until the driver writes an empty text. Many drives keep
    //! their fault until a person acknowledges it: write it as long as the drive
    //! says it, and the robot does not move again by surprise.
    //! @code
    //! void read(robotik::RobotIo& p_io) noexcept override
    //! {
    //!     p_io.measureFault(m_elbow.id(), m_bus.isHot(3) ? "too hot" : "");
    //! }
    //! @endcode
    //! @param p_joint Joint that this motor moves.
    //! @param p_why Why, in words for the operator; never null. The text lives
    //!   as long as the backend (a string literal is best): nothing is copied.
    // -------------------------------------------------------------------------
    void measureFault(JointId p_joint, char const* p_why) noexcept
    {
        m_joints.faults[p_joint] = p_why;
    }

    // -------------------------------------------------------------------------
    //! Writes where the base really is (a floating base, a mobile robot).
    //! @param p_base Pose and velocity in the world.
    // -------------------------------------------------------------------------
    void measureBase(BaseState const& p_base)
    {
        *m_base = p_base;
        m_base_measured = true;
    }

    // -------------------------------------------------------------------------
    //! Finds a joint that turns, by a name written in the code.
    //! @param p_name Joint name in the URDF.
    //! @return Its typed handle.
    //! @throws std::invalid_argument when there is no such joint, or it
    //!   slides.
    // -------------------------------------------------------------------------
    [[nodiscard]] Revolute requireRevolute(std::string_view p_name) const
    {
        JointId const id = findJoint(p_name);
        if (id == NO_JOINT || isPrismatic(id))
        {
            raise<std::invalid_argument>("No revolute joint '" +
                                        std::string(p_name) + "'");
        }
        return Revolute{ id, m_joints.owner };
    }

    // -------------------------------------------------------------------------
    //! Finds a joint that slides, by a name written in the code.
    //! @param p_name Joint name in the URDF.
    //! @return Its typed handle.
    //! @throws std::invalid_argument when there is no such joint, or it
    //!   turns.
    // -------------------------------------------------------------------------
    [[nodiscard]] Prismatic requirePrismatic(std::string_view p_name) const
    {
        JointId const id = findJoint(p_name);
        if (id == NO_JOINT || !isPrismatic(id))
        {
            raise<std::invalid_argument>("No prismatic joint '" +
                                        std::string(p_name) + "'");
        }
        return Prismatic{ id, m_joints.owner };
    }

    // -------------------------------------------------------------------------
    //! @return Id of the joint named @p p_name, or @ref NO_JOINT. A linear
    //!   search: find a joint once, when the backend is attached.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointId findJoint(std::string_view p_name) const
    {
        for (std::size_t i = 0; i < m_joints.names.size(); ++i)
        {
            if (m_joints.names[i] == p_name)
            {
                return static_cast<JointId>(i);
            }
        }
        return NO_JOINT;
    }

    // -------------------------------------------------------------------------
    //! Takes the "base was measured" mark, for the runtime: true once after
    //! each @ref measureBase.
    //! @return True when the backend wrote the base since the last call.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool takeBaseMeasured()
    {
        bool const measured = m_base_measured;
        m_base_measured = false;
        return measured;
    }

    //! @return Number of joints; their ids are 0 to this number minus one.
    [[nodiscard]] JointId countJoints() const
    {
        return static_cast<JointId>(m_joints.names.size());
    }

    //! @return Name of joint @p p_id in the URDF.
    [[nodiscard]] std::string const& jointName(JointId p_id) const
    {
        return m_joints.names[p_id];
    }

    //! @return True for a joint that slides (in m), false for one that turns.
    [[nodiscard]] bool isPrismatic(JointId p_id) const
    {
        return m_joints.types[p_id] == JointType::Prismatic;
    }

    //! @return How the command of joint @p p_id is to be read.
    [[nodiscard]] JointMode mode(JointId p_id) const
    {
        return m_joints.modes[p_id];
    }

    //! @return Target of joint @p p_id: a position in position mode, a speed
    //!   in velocity mode (SI unit of the joint). A position is the one that
    //!   the encoder must read (see @ref offset).
    [[nodiscard]] double target(JointId p_id) const
    {
        double const target = m_joints.targets[p_id];
        return isPositionMode(mode(p_id)) ? target - offset(p_id) : target;
    }

    //! @return Effort computed by the last @ref control (N.m or N).
    [[nodiscard]] double effort(JointId p_id) const
    {
        return m_joints.efforts[p_id];
    }

    //! @return Last measured position of joint @p p_id (rad or m), as the encoder
    //!   read it.
    [[nodiscard]] double position(JointId p_id) const
    {
        return m_joints.positions[p_id] - offset(p_id);
    }

    // -------------------------------------------------------------------------
    //! The error of an encoder, from the calibration of this machine. A driver
    //! does not use it: @ref measureJoint adds it, @ref target and
    //! @ref position remove it. So the driver works with what its encoders
    //! read, and the robot with the positions of its model.
    //! @return What to add to the encoder of joint @p p_id (rad or m).
    // -------------------------------------------------------------------------
    [[nodiscard]] double offset(JointId p_id) const
    {
        return m_joints.offsets.empty() ? 0.0 : m_joints.offsets[p_id];
    }

    // -------------------------------------------------------------------------
    //! @return Where the base really is: the pose the runtime starts from
    //!   at a reset, then the last @ref measureBase.
    // -------------------------------------------------------------------------
    [[nodiscard]] BaseState const& trueBase() const
    {
        return *m_base;
    }

private:

    // -------------------------------------------------------------------------
    //! @return The index of a handle found on this robot.
    // -------------------------------------------------------------------------
    template <class Position>
    [[nodiscard]] JointId idOf(JointHandle<Position> p_joint) const
    {
        if (!p_joint || p_joint.m_owner != m_joints.owner)
        {
            raise<std::logic_error>("This joint handle is empty, or comes from "
                                    "another robot: find the joint in attach");
        }
        return p_joint.m_id;
    }

    // -------------------------------------------------------------------------
    //! Notes that the driver gave the position of a joint.
    // -------------------------------------------------------------------------
    void markMeasured(JointId p_id) noexcept
    {
        if (!m_joints.measured.empty())
        {
            m_joints.measured[p_id] = 1U;
        }
    }

    //! The arrays of the joints.
    Joints m_joints;
    //! The true base of the robot.
    BaseState* m_base;
    //! The joint loops of the robot.
    Control m_control;
    //! What @ref m_control works on.
    void* m_owner;
    //! @ref measureBase was called since the last @ref takeBaseMeasured.
    bool m_base_measured = false;
};

} // namespace robotik
