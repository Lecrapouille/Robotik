// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TimeLaw.hpp
//! Private interface of the time law of a move: how fast each joint goes
//! from its start state to its goal, under the limits.
//!
//! Two laws: Ruckig (the only file that includes the library is
//! Ruckig/RuckigLaw.cpp) and a quintic curve, kept as a fallback that needs
//! no library. The public headers name none of them.
//!
//! @par Contract
//! - Promises: after a successful @ref robotik::detail::TimeLaw::plan,
//!   @c at(0) gives the start state and @c at(duration) the goal at rest.
//! - Expects: limits already scaled, finite and positive; one value per
//!   joint everywhere.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Motion/Motion.hpp"
#include "RobotIK/Robot/Motion/MotionLimits.hpp"
#include "RobotIK/Robot/Motion/MotionPlanning.hpp"

#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace robotik::detail
{

// ****************************************************************************
//! What a time law needs: the start, the goal and the limits of each joint.
// ****************************************************************************
struct TimeLawInput
{
    MotionState const& from;                 //!< Start state.
    std::span<double const> goal;            //!< Goal positions, at rest.
    std::span<double const> velocity;        //!< Largest speeds.
    std::span<double const> acceleration;    //!< Largest accelerations.
    std::span<double const> jerk;            //!< Largest jerks.
    std::optional<Seconds> minimum_duration; //!< Slower, never shorter.
};

// ****************************************************************************
//! A time law: plans once, then gives the state at any time.
// ****************************************************************************
class TimeLaw
{
public:

    virtual ~TimeLaw() = default;

    // ------------------------------------------------------------------------
    //! Plans the move. Only a failure allocates.
    //! @return Its duration, or why it cannot be planned.
    // ------------------------------------------------------------------------
    [[nodiscard]] virtual Result<Seconds> plan(TimeLawInput const& p_input) = 0;

    // ------------------------------------------------------------------------
    //! Writes the state at a time of the planned move.
    // ------------------------------------------------------------------------
    virtual void at(Seconds p_time, MotionState& p_state) const = 0;
};

//! The jerk-limited law (double S profile) of Ruckig; starts from any state.
[[nodiscard]] std::unique_ptr<TimeLaw> makeRuckigLaw(std::size_t p_joints);

//! The quintic law, from rest to rest only: the fallback without a library.
[[nodiscard]] std::unique_ptr<TimeLaw> makeQuinticLaw(std::size_t p_joints);

// ****************************************************************************
//! The numbers of a joint move, one per joint of the move. A second move of as
//! many joints uses the same memory.
// ****************************************************************************
struct JointMoveInput
{
    std::vector<double> goal;         //!< Inside the limits of each joint.
    std::vector<double> velocity;     //!< Scaled.
    std::vector<double> acceleration; //!< Scaled.
    std::vector<double> jerk;         //!< Scaled.

    //! Takes the memory for @p_count joints.
    void resize(std::size_t p_count)
    {
        goal.resize(p_count);
        velocity.resize(p_count);
        acceleration.resize(p_count);
        jerk.resize(p_count);
    }
};

// ----------------------------------------------------------------------------
//! Checks a joint move, then plans its time law: what @ref planJointMove and
//! @ref JointMover share. Without a failure, it allocates nothing when
//! @p_input has the right size.
//! @param[out] p_input Filled.
//! @param p_law Made for as many joints.
//! @return The duration of the move, or why it cannot be planned.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<Seconds> planLaw(JointSet const& p_joints,
                                      std::span<JointId const> p_ids,
                                      MotionState const& p_from,
                                      std::span<double const> p_goal,
                                      MotionLimits const& p_limits,
                                      std::optional<Seconds> p_duration,
                                      ContinuousTurn p_turn,
                                      JointMoveInput& p_input,
                                      TimeLaw& p_law);

//! @ref limitsOf into a structure that has its memory.
void readLimits(JointSet const& p_joints,
                double p_speed_scale,
                MotionLimits& p_limits);

//! @ref commandedState into a state that has its memory.
void readCommandedState(JointSet const& p_joints,
                        std::span<JointId const> p_ids,
                        MotionState& p_state);

} // namespace robotik::detail
