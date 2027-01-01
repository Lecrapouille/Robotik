// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file JointTypes.hpp
//! Names the joints, their kinds and their command modes. Robots and motor
//! drivers share these types.
//!
//! A backend (a physics engine, a hardware driver) reads the commands of
//! the joints and writes what it measures. It must not see the robot class
//! (@ref robotik::JointSet is in the Robot layer), so the few types both
//! sides need are here, in the hardware abstraction layer.
//!
//! @par Contract
//! - Promises: plain types, no state; a @ref robotik::Revolute and a
//!   @ref robotik::Prismatic cannot be mixed up.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cstdint>

namespace robotik
{

//! Index of a joint in its @ref JointSet (untyped).
using JointId = std::uint16_t;
//! No joint (e.g. not found).
inline constexpr JointId NO_JOINT = 0xFFFFU;

// ****************************************************************************
//! Whether a joint turns or slides, as declared in the robot model file.
// ****************************************************************************
enum class JointType : std::uint8_t
{
    //! Revolute with position limits (an arm joint).
    Revolute,
    //! Revolute without position limits (wheels).
    Continuous,
    //! Sliding joint (a linear axis, a gripper finger).
    Prismatic,
};

// ****************************************************************************
//! How the command of a joint is interpreted.
//!
//! The mode is set by the command: @c JointSet::moveTo selects
//! @c Position, @c JointSet::follow @c Track, @c JointSet::spin
//! @c Velocity, @c JointSet::push @c Effort, @c JointSet::release
//! @c Disabled.
// ****************************************************************************
enum class JointMode : std::uint8_t
{
    Disabled, //!< No effort, no gravity compensation: the joint is free.
    Position, //!< PD loop toward a rate-limited reference.
    Track,    //!< PD loop on a reference, its speed and acceleration.
    Velocity, //!< Proportional velocity loop.
    Effort,   //!< Raw effort, clamped to the limit.
};

// ----------------------------------------------------------------------------
//! Tells whether the command of a joint is a position (position or track
//! mode): the target of a jog, the value to hold.
//! @param p_mode Mode of the joint.
//! @return True when the joint servos a position.
// ----------------------------------------------------------------------------
[[nodiscard]] constexpr bool isPositionMode(JointMode p_mode)
{
    return p_mode == JointMode::Position || p_mode == JointMode::Track;
}

// ****************************************************************************
//! Typed handle on a joint: the unit is part of the type, so a revolute
//! joint cannot be given meters by mistake.
//!
//! @code
//! robotik::Revolute const elbow = joints.requireRevolute("joint3");
//! if (elbow)
//!     joints.moveTo(elbow, Radians(0.8)); // joints.moveTo(elbow, Length(1))
//!     does not compile
//! @endcode
//!
//! Only a robot makes a handle that names a joint (@c JointSet::requireRevolute,
//! @c bindJoints, @c RobotIo::requireRevolute): it has checked that the joint
//! exists and that it turns or slides. A program can make an empty handle, to
//! fill later. The robot refuses an empty handle, and the one of another robot:
//! the same index may be another joint there.
//!
//! @tparam Position @c Radians or @c Length.
// ****************************************************************************
template <class Position>
class JointHandle
{
    // They check the kind of the joint, then make its handle.
    friend class JointSet;
    friend class RobotIo;

public:

    // ------------------------------------------------------------------------
    //! An empty handle: no joint.
    // ------------------------------------------------------------------------
    JointHandle() = default;

    // ------------------------------------------------------------------------
    //! @return Index of the joint, for the functions that take any joint; @ref
    //!   NO_JOINT when the handle is empty.
    // ------------------------------------------------------------------------
    [[nodiscard]] JointId id() const
    {
        return m_id;
    }

    // ------------------------------------------------------------------------
    //! @return True when the handle names a joint.
    // ------------------------------------------------------------------------
    [[nodiscard]] explicit operator bool() const
    {
        return m_id != NO_JOINT;
    }

private:

    //! @param p_id Joint, of the kind of this handle.
    //! @param p_owner Number of the joint set.
    JointHandle(JointId p_id, std::uint32_t p_owner)
        : m_id(p_id), m_owner(p_owner)
    {
    }

    //! Index in the joint set.
    JointId m_id = NO_JOINT;
    //! Number of the joint set that made the handle; zero when it is empty.
    std::uint32_t m_owner = 0U;
};

//! Revolute or continuous joint (rad, rad/s, N.m).
using Revolute = JointHandle<Radians>;
//! Prismatic joint (m, m/s, N).
using Prismatic = JointHandle<Length>;

} // namespace robotik
