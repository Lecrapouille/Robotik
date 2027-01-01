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
//! @tparam Position @c Radians or @c Length.
// ****************************************************************************
template <class Position>
struct JointHandle
{
    //! Index in the @ref JointSet, or @ref NO_JOINT.
    JointId id = NO_JOINT;
    //! Number of the @ref JointSet that made the handle, or zero for a handle
    //! made from an index. The joint set refuses the handle of another robot:
    //! the same index may be another joint there.
    std::uint16_t owner = 0U;

    // ------------------------------------------------------------------------
    //! @return True when the handle names a joint.
    // ------------------------------------------------------------------------
    [[nodiscard]] explicit operator bool() const
    {
        return id != NO_JOINT;
    }
};

//! Revolute or continuous joint (rad, rad/s, N.m).
using Revolute = JointHandle<Radians>;
//! Prismatic joint (m, m/s, N).
using Prismatic = JointHandle<Length>;

} // namespace robotik
