// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Axis.hpp
//! One joint of a robot, commanded and read as an object: "the shoulder, go to
//! 0.3 rad".
//!
//! @par Contract
//! - Promises: no copy of the data of the joint, no search by name and no
//!   allocation. Each call is the one of @ref robotik::JointSet with a handle.
//! - Expects: the robot lives longer than the axis.
//! - Errors: those of @ref robotik::JointSet, for example @c std::logic_error
//!   when a skill holds the joint.
//! - Real time: yes, each call may be in the control cycle.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <string>
#include <string_view>

namespace robotik
{

// ****************************************************************************
//! A joint with its robot: what a @ref JointHandle and its @ref JointSet do
//! together.
//!
//! Why: a handle says which joint, and only the set of joints commands it. The
//! axis keeps both, and the program reads as the sentence of a person. The unit stays in the type: an angle given
//! to a joint that slides does not compile.
//!
//! When: a program that names its joints. @c robotik-gen writes one method per
//! joint that returns its axis (doc/guides/compile-a-robot.md). For a loop over
//! all the joints, use @ref JointSet with a @ref JointId.
//!
//! How: a pointer and a handle, 16 bytes. Make it when you need it, do not
//! store many of them: the positions stay in the arrays of the set.
//!
//! @code
//! robotik::Axis const shoulder(joints, joints.requireRevolute("joint2"));
//! shoulder.moveTo(0.3_rad);
//! if (shoulder.hasReached(0.02_rad))
//!     std::cout << shoulder.position() << '\n';
//! @endcode
//!
//! @tparam Position @c Radians or @c Length.
// ****************************************************************************
template <class Position>
class Axis
{
public:

    //! @param p_joints Joints of the robot.
    //! @param p_joint The joint, found on this robot.
    Axis(JointSet& p_joints, JointHandle<Position> p_joint)
        : m_joints(&p_joints), m_joint(p_joint)
    {
    }

    //! Goes to a position (@ref JointSet::moveTo), at half of the largest speed
    //! of the model, unless @ref JointGains::speed_ratio says another part.
    //! @param p_position An angle for a joint that turns (radians or degrees), a
    //!   length for one that slides.
    template <SameQuantity<Position> Quantity>
    void moveTo(Quantity p_position) const
    {
        m_joints->moveTo(m_joints->idOf(m_joint), Position(p_position).value());
    }

    //! The same, slower. For a move that lasts a given time, or that starts
    //! softly, give a trajectory to a @ref TrajectoryPlayer.
    //! @param p_position An angle or a length.
    //! @param p_speed Largest speed for this move only. A motor with its own
    //!   position loop limits its speed by itself: set it in its driver.
    template <SameQuantity<Position> Quantity>
    void moveTo(Quantity p_position, VelocityOf<Position> p_speed) const
    {
        m_joints->moveTo(m_joints->idOf(m_joint),
                         Position(p_position).value(),
                         p_speed.value());
    }

    //! @return True when the move is done and the joint is slow
    //!   (@ref JointSet::hasReached).
    template <SameQuantity<Position> Quantity>
    [[nodiscard]] bool hasReached(Quantity p_tolerance) const
    {
        return m_joints->hasReached(m_joints->idOf(m_joint),
                                    Position(p_tolerance).value());
    }

    //! Follows a reference given at each step, for a path that the program
    //! computes (@ref JointSet::follow).
    //! @param p_position Reference for the end of the step.
    //! @param p_velocity Its speed.
    //! @param p_acceleration Its acceleration.
    void follow(Position p_position,
                VelocityOf<Position> p_velocity,
                AccelerationOf<Position> p_acceleration =
                    AccelerationOf<Position>(0.0)) const
    {
        m_joints->follow(m_joints->idOf(m_joint),
                         p_position.value(),
                         p_velocity.value(),
                         p_acceleration.value());
    }

    //! Turns or slides at a constant speed (@ref JointSet::spin).
    void spin(VelocityOf<Position> p_velocity) const
    {
        m_joints->spin(m_joints->idOf(m_joint), p_velocity.value());
    }

    //! Applies a torque or a force (@ref JointSet::push).
    void push(EffortOf<Position> p_effort) const
    {
        m_joints->push(m_joints->idOf(m_joint), p_effort.value());
    }

    //! Stays where it is now.
    void hold() const
    {
        m_joints->hold(m_joints->idOf(m_joint));
    }

    //! Becomes free: a loaded joint falls.
    void release() const
    {
        m_joints->release(m_joints->idOf(m_joint));
    }

    //! @return The measured position.
    [[nodiscard]] Position position() const
    {
        return m_joints->position(m_joint);
    }

    //! @return The measured speed.
    [[nodiscard]] VelocityOf<Position> velocity() const
    {
        return m_joints->velocity(m_joint);
    }

    //! @return The effort of the last control.
    [[nodiscard]] EffortOf<Position> effort() const
    {
        return m_joints->effort(m_joint);
    }

    //! @return Its name in the model of the robot.
    [[nodiscard]] std::string const& name() const
    {
        return m_joints->name(m_joint);
    }

    //! @return The handle, for the functions that take one.
    [[nodiscard]] JointHandle<Position> handle() const
    {
        return m_joint;
    }

private:

    JointSet* m_joints;            //!< Of the robot.
    JointHandle<Position> m_joint; //!< Checked at each call: one compare.
};

// ----------------------------------------------------------------------------
//! Finds a joint by its name, once, before the robot moves: for a robot that the
//! program does not know at the build (a file given by a person). The program
//! then commands it as the one of a generated class.
//!
//! @code
//! robotik::Axis<robotik::Radians> const shoulder =
//!     robotik::require(robotik::axis<robotik::Radians>(joints, "joint2"));
//! shoulder.moveTo(0.3_rad);
//! @endcode
//! @tparam Position @c Radians for a joint that turns, @c Length for one that
//!   slides.
//! @param p_joints Joints of the robot, which must live longer.
//! @param p_name Name in the model of the robot.
//! @return The joint, or why not: no such name, or a joint of the other kind.
// ----------------------------------------------------------------------------
template <class Position>
[[nodiscard]] Result<Axis<Position>> axis(JointSet& p_joints,
                                          std::string_view p_name)
{
    JointHandle<Position> joint;
    ROBOTIK_TRY(bindJoints(p_joints, { { p_name, joint } }));
    return Axis<Position>(p_joints, joint);
}

} // namespace robotik
