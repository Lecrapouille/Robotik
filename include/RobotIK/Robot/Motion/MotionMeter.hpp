// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MotionMeter.hpp
//! Measures how smoothly the joints of a robot move: acceleration, jerk and
//! the error to the reference of a planned move, with their largest values
//! since the last reset.
//!
//! Why: a move can reach its target and still shake the arm or the part it
//! carries. The meter turns this into numbers that a scenario can test: the
//! mission publishes them as the metrics @c motion.<robot>.max_acceleration,
//! @c max_jerk and @c max_tracking_error, so an assertion such as
//! @c (< motion.arm.max_jerk 50) fails when a change makes the moves rougher.
//! Each robot runtime owns one and updates it at each step.
//!
//! @par Contract
//! - Promises: @ref robotik::MotionMeter::update reads the measured speeds
//!   of the joints, never the commands; the acceleration and the jerk are
//!   finite differences smoothed by a low-pass filter of time constant
//!   @ref robotik::MotionMeter::FILTER. The two first updates after a reset
//!   only fill the filters: their maxima stay zero. The tracking error is
//!   counted on joints in track mode only (@ref robotik::JointSet::follow): a
//!   position step (@c moveTo) is not a tracked move. No allocation after
//!   the first update.
//! - Expects: updates with a growing time.
//! - Errors: none; an update with a time that does not grow is ignored.
//! - Units: each joint in its own unit (rad or m, per s, s², s³).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Hal/JointTypes.hpp"

#include <cstddef>
#include <vector>

namespace robotik
{

class JointSet;

// ****************************************************************************
//! @brief Acceleration, jerk and tracking error of the joints, with maxima.
//!
//! Why: a time law can respect its limits on paper and still shake the arm
//! (a gain too high, a contact, a blend). The planner cannot see that; only
//! the measures can. The mission publishes the maxima as metrics
//! (@c motion.<robot>.max_jerk) for the scenario assertions.
//!
//! When: the @ref RobotRuntime updates one meter per robot after each step;
//! read it with @ref RobotRuntime::getMotionMeter.
//!
//! Why a filter: two finite differences of a simulated speed amplify the
//! noise of each contact; 20 ms keeps the shape of a 0.4 s ramp.
//!
//! @code
//! robotik::MotionMeter meter;
//! for (int i = 1; i <= 100; ++i)
//! {
//!     arm.step(0.01_s);
//!     meter.update(arm.robot().getJoints(), robotik::Seconds(0.01 * i));
//! }
//! double const jerk = meter.getMaxJerk(); // largest of all joints
//! @endcode
// ****************************************************************************
class MotionMeter
{
public:

    //! Time constant of the low-pass filters of acceleration and jerk.
    static constexpr Seconds FILTER{ 0.02 };

    // ------------------------------------------------------------------------
    //! Reads the joints at time @p_time and updates the measures and maxima.
    // ------------------------------------------------------------------------
    void update(JointSet const& p_joints, Seconds p_time);

    // ------------------------------------------------------------------------
    //! Forgets the measures and the maxima (a new run, a teleport). Keeps the
    //! memory: a later @ref update of as many joints does not allocate.
    // ------------------------------------------------------------------------
    void reset();

    // ------------------------------------------------------------------------
    //! Reserves the memory of @p p_joints joints, so that @ref update does
    //! not allocate (call it before the control loop starts).
    //! @param p_joints Number of joints of the robot.
    // ------------------------------------------------------------------------
    void reserve(std::size_t p_joints);

    //! @return The largest filtered acceleration of any joint since reset.
    [[nodiscard]] double getMaxAcceleration() const
    {
        return m_max_acceleration;
    }

    //! @return The largest filtered jerk of any joint since reset.
    [[nodiscard]] double getMaxJerk() const
    {
        return m_max_jerk;
    }

    //! @return The largest |reference - position| of a tracked joint.
    [[nodiscard]] double getMaxTrackingError() const
    {
        return m_max_tracking_error;
    }

    //! @return The filtered acceleration of joint @p_id (zero before update).
    [[nodiscard]] double getAcceleration(JointId p_id) const
    {
        return p_id < m_acceleration.size() ? m_acceleration[p_id] : 0.0;
    }

    //! @return The filtered jerk of joint @p_id (zero before update).
    [[nodiscard]] double getJerk(JointId p_id) const
    {
        return p_id < m_jerk.size() ? m_jerk[p_id] : 0.0;
    }

    //! @return |reference - position| of joint @p_id, zero when not tracked.
    [[nodiscard]] double getTrackingError(JointId p_id) const
    {
        return p_id < m_tracking_error.size() ? m_tracking_error[p_id] : 0.0;
    }

private:

    std::vector<double> m_velocity;
    std::vector<double> m_acceleration;
    std::vector<double> m_jerk;
    std::vector<double> m_tracking_error;
    double m_time = 0.0;
    //! Updates since reset: the filters need two before a maximum counts.
    unsigned m_updates = 0;
    double m_max_acceleration = 0.0;
    double m_max_jerk = 0.0;
    double m_max_tracking_error = 0.0;
};

} // namespace robotik
