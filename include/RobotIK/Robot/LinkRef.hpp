// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LinkRef.hpp
//! Keeps the identity of a robot part after finding it by name, so later calls
//! do not search again.
//!
//! Why: finding a link by its name walks the tree of the robot and compares
//! text. That is fine once, too slow for a sensor that reads its link at
//! every step (doc/architecture/13-fast-data.md). When: find the link in a
//! constructor, @c setup or the first update; keep the handle; read the
//! pose with it at each step.
//!
//! @par Contract
//! - Promises: a @ref robotik::LinkRef stays good for the life of the robot
//!   that made it, across resets (the kinematic model is built once).
//! - Expects: code uses it only on the robot that made it.
//! - Errors: a handle from another robot, or never found, is a mistake in
//!   the code: @ref robotik::Robot::getWorldPose throws @c std::logic_error.
// ****************************************************************************

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

namespace robotik
{

class Robot;

// ****************************************************************************
//! A link of the robot (the arm segment, the wrist...), found once.
//!
//! Why: finding a link by its name walks the tree of the robot and compares
//! strings. That is fine once, too slow for a sensor that reads its link
//! 1000 times a second. @ref Robot::requireLink does the search once;
//! @ref Robot::getWorldPose then reads the pose with no search.
//!
//! The handle identifies a robot and one of its reference frames. Callers
//! cannot read or change its contents. It does not contain a simulated world
//! object. @ref Robot::getWorldPose checks the robot owner with one integer
//! comparison. A default handle or one from another robot throws @c
//! std::logic_error instead of returning the wrong position.
//!
//! The handle stays valid across resets because the robot model is built once.
//! A new robot needs new handles, even if it uses the same model file.
//!
//! @code
//! robotik::LinkRef const wrist = robot.requireLink("link6"); // once
//! robotik::Pose const pose = robot.getWorldPose(wrist);    // every step
//! @endcode
// ****************************************************************************
class LinkRef
{
    // The robot alone makes a handle and reads it.
    friend class Robot;

public:

    // -------------------------------------------------------------------------
    //! Builds a handle that names no link; @ref Robot::getWorldPose refuses
    //! it. Get a real one from @ref Robot::requireLink.
    // -------------------------------------------------------------------------
    LinkRef() = default;

private:

    //! Value of @ref m_frame for the robot base.
    static constexpr std::size_t BASE = std::numeric_limits<std::size_t>::max();

    // -------------------------------------------------------------------------
    //! @param p_robot Serial number of the robot that made it.
    //! @param p_frame Index of the link in the kinematic model, or @ref BASE.
    // -------------------------------------------------------------------------
    LinkRef(std::uint64_t p_robot, std::size_t p_frame)
        : m_robot(p_robot), m_frame(p_frame)
    {
    }

private:

    //! Serial number of the robot that made it; 0 for none.
    std::uint64_t m_robot = 0;
    //! Index of the link in the kinematic model, or @ref BASE.
    std::size_t m_frame = BASE;
};

} // namespace robotik
