// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file WheelOdometry.hpp
//! Keeps where a mobile base thinks it is, from the speeds of its wheels:
//! the odometry.
//!
//! At each period the robot reads the velocity of its base from the wheel
//! encoders (@ref robotik::MobileBase::getVelocity) and adds the small move
//! it makes. The error grows with the distance: a wheel a little smaller
//! than the robot file, a wheel that slips. A landmark (a tag, a line of a
//! known floor) gives a fix that replaces the drifted pose.
//!
//! @par Contract
//! - Promises: every method allocates nothing, takes no lock and throws
//!   nothing: they may run at every control period.
//! - Expects: the velocity is in the frame of the base (forward, sideways,
//!   turn), as @ref robotik::MobileBase::getVelocity gives it.
//! - Limits: planar: the height, roll and pitch of the start pose are kept.
//!   No filter: a fix is taken as it is (the caller weighs it).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/Measurements.hpp"

namespace robotik
{

// ****************************************************************************
//! The estimated pose of a mobile base, moved by the measured velocity of its
//! base.
//!
//! Why: every mobile robot integrates its wheels the same way, and the
//! result must be in the form that the skills read (@ref Robot::getBase).
//! One class does it once, along an exact arc (@ref robotik::integrate),
//! and gives a @ref BaseState that the localization writes with
//! @ref RobotRuntime::estimateBase (scenario @c localization: @c plugin).
//!
//! How: @ref update moves the pose by the velocity during the period;
//! @ref correct replaces the pose by a fix and keeps the velocity.
//!
//! Limits: see the file contract. The velocity of @ref getState is the last
//! one given, in world axes at the middle of the last period.
//!
//! @code
//! // Once, at the start pose that the robot knows.
//! robotik::WheelOdometry odometry;
//! odometry.reset(start);
//! // At each period: the wheels, then what the skills read.
//! odometry.update(base.getVelocity(), dt);
//! runtime.estimateBase(odometry.getState());
//! // A landmark seen: the drift is gone.
//! odometry.correct(fix);
//! @endcode
// ****************************************************************************
class WheelOdometry
{
public:

    // -------------------------------------------------------------------------
    //! Starts again from @p p_pose, at rest. Call it at the start of a run.
    // -------------------------------------------------------------------------
    void reset(Pose const& p_pose) noexcept;

    // -------------------------------------------------------------------------
    //! Moves the pose by @p p_velocity during @p p_dt. Call it at each period
    //! with the velocity measured by the wheels.
    // -------------------------------------------------------------------------
    void update(PlanarVelocity const& p_velocity, Seconds p_dt) noexcept;

    // -------------------------------------------------------------------------
    //! Replaces the pose by @p p_pose, a fix from a landmark. The velocity
    //! stays: the base does not stop because it was seen.
    // -------------------------------------------------------------------------
    void correct(Pose const& p_pose) noexcept;

    //! @return The estimated pose and velocity of the base in the world, in
    //!   the form of @ref RobotRuntime::estimateBase.
    [[nodiscard]] BaseState const& getState() const noexcept
    {
        return m_state;
    }

    //! @return The estimated pose of the base in the world.
    [[nodiscard]] Pose const& getPose() const noexcept
    {
        return m_state.pose;
    }

    //! @return The last velocity given to @ref update, in the frame of the
    //!   base.
    [[nodiscard]] PlanarVelocity const& getVelocity() const noexcept
    {
        return m_velocity;
    }

private:

    BaseState m_state{};
    PlanarVelocity m_velocity{};
};

} // namespace robotik
