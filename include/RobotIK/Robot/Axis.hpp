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

#include "RobotIK/Robot/Joints.hpp"

#include <string>

namespace robotik
{

// ****************************************************************************
//! A joint with its robot: what a @ref JointHandle and its @ref JointSet do
//! together.
//!
//! Why: with a handle, a program writes the set of joints at each call,
//! @c joints.moveTo(shoulder, 0.3_rad). The axis keeps both, and the program
//! reads as the sentence of a person. The unit stays in the type: an angle given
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

    //! Goes to a position (@ref JointSet::moveTo).
    //! @param p_position An angle for a joint that turns (radians or degrees), a
    //!   length for one that slides.
    template <SameQuantity<Position> Quantity>
    void moveTo(Quantity p_position) const
    {
        m_joints->moveTo(m_joint, Position(p_position));
    }

    //! @return True when the move is done and the joint is slow
    //!   (@ref JointSet::hasReached).
    template <SameQuantity<Position> Quantity>
    [[nodiscard]] bool hasReached(Quantity p_tolerance) const
    {
        return m_joints->hasReached(m_joint, Position(p_tolerance));
    }

    //! Turns or slides at a constant speed (@ref JointSet::spin).
    void spin(VelocityOf<Position> p_velocity) const
    {
        m_joints->spin(m_joint, p_velocity);
    }

    //! Applies a torque or a force (@ref JointSet::push).
    void push(EffortOf<Position> p_effort) const
    {
        m_joints->push(m_joint, p_effort);
    }

    //! Stays where it is now.
    void hold() const
    {
        m_joints->hold(m_joint);
    }

    //! Becomes free: a loaded joint falls.
    void release() const
    {
        m_joints->release(m_joint);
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

} // namespace robotik
