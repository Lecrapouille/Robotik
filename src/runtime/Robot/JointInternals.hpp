// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2027 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file JointInternals.hpp
//! What the libraries do with the joints, and a program does not.
//!
//! A program commands the joints and reads them (@ref robotik::JointSet). The
//! libraries also build them from a model file, run their loops, and ask which
//! actuator guards them. Those functions are here, out of the public headers:
//! a reader of @c JointSet then sees only what a program needs.
//!
//! @par Contract
//! For the libraries and the tests only. Each function calls the private method
//! of the same name: read its comment in Joints.hpp.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Joints.hpp"

#include <optional>
#include <span>
#include <string>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! The door to the private part of @ref JointSet.
//! @code
//! robotik::JointSet joints;
//! robotik::Revolute const elbow =
//!     robotik::JointInternals::add(joints, "elbow", robotik::RevoluteLimits{});
//! @endcode
// ****************************************************************************
struct JointInternals
{
    //! Appends a joint that turns.
    static Revolute add(JointSet& p_joints,
                        std::string p_name,
                        RevoluteLimits const& p_limits,
                        bool p_continuous = false)
    {
        return p_joints.add(std::move(p_name), p_limits, p_continuous);
    }

    //! Appends a joint that slides.
    static Prismatic add(JointSet& p_joints,
                         std::string p_name,
                         PrismaticLimits const& p_limits)
    {
        return p_joints.add(std::move(p_name), p_limits);
    }

    //! Runs the loop of every joint once.
    static void control(JointSet& p_joints, Seconds p_dt)
    {
        p_joints.control(p_dt);
    }

    //! @return Lowest and highest position, in the unit of the joint.
    [[nodiscard]] static std::pair<double, double>
    range(JointSet const& p_joints, JointId p_id)
    {
        return p_joints.range(p_id);
    }

    //! @return The position to use, or nothing when it is outside the limits.
    [[nodiscard]] static std::optional<double>
    fitToRange(JointSet const& p_joints, JointId p_id, double p_position)
    {
        return p_joints.fitToRange(p_id, p_position);
    }

    //! @return The resources of the actuators that move the joint.
    [[nodiscard]] static std::span<ResourceId const>
    guards(JointSet const& p_joints, JointId p_id)
    {
        return p_joints.guards(p_id);
    }

    //! @return Among them, the one that moves the fewest joints.
    [[nodiscard]] static ResourceId
    findNarrowestGuard(JointSet const& p_joints, JointId p_id)
    {
        return p_joints.findNarrowestGuard(p_id);
    }

    //! @return The manager of these resources, or null.
    [[nodiscard]] static ResourceManager const*
    arbiter(JointSet const& p_joints)
    {
        return p_joints.arbiter();
    }
};

} // namespace robotik
