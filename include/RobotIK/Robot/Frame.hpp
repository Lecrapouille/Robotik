// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Frame.hpp
//! One link of a robot, read as an object: "the flange, where are you?".
//!
//! @par Contract
//! - Promises: no search by name and no allocation.
//! - Expects: the robot lives longer than the frame.
//! - Errors: those of @ref robotik::Robot::framePose.
//! - Real time: yes, each call may be in the control cycle.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Robot.hpp"

namespace robotik
{

// ****************************************************************************
//! A link with its robot: what a @ref LinkRef and its @ref Robot do together, as
//! @ref Axis does for a joint. @c robotik-gen writes one method per link that
//! returns it.
//!
//! @code
//! robotik::Frame const flange(robot, robot.requireLink("flange"));
//! double const height = flange.pose().position.z;
//! @endcode
// ****************************************************************************
class Frame
{
public:

    //! @param p_robot The robot.
    //! @param p_link Its link, found on this robot.
    Frame(Robot const& p_robot, LinkRef p_link)
        : m_robot(&p_robot), m_link(p_link)
    {
    }

    //! @return Where it is, in the base of the robot (measured joints).
    [[nodiscard]] Pose pose() const
    {
        return m_robot->framePose(m_link);
    }

    //! @return Where it is in the world (estimated base).
    [[nodiscard]] Pose worldPose() const
    {
        return m_robot->worldPose(m_link);
    }

    //! @return The handle, for the functions that take one.
    [[nodiscard]] LinkRef link() const
    {
        return m_link;
    }

private:

    Robot const* m_robot; //!< Its robot.
    LinkRef m_link;       //!< Checked at each call: one compare.
};

} // namespace robotik
