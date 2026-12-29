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

#include <memory>
#include <optional>
#include <span>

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
    //! Plans the move.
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

} // namespace robotik::detail
