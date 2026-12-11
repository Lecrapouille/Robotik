// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Pacer.hpp
//! Controls how quickly a program runs a mission: at full speed, in real time,
//! or at the hardware rate.
//!
//! The time of a mission (@ref robotik::Clock) says *what* time it is; the
//! pace says *when* the host does the next step. A test in CI runs as fast
//! as possible; the simulator runs in real time so that a person can watch;
//! a real robot runs at the period of its bus. The mission is the same in
//! the three cases: only the host loop changes.
//!
//! @par Contract
//! - Promises: @ref robotik::allowedTime never returns a negative time.
//! - Expects: the host asks it once per frame, with the wall time since the
//!   last frame.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cstdint>
#include <limits>

namespace robotik
{

// ****************************************************************************
//! The pace chosen by a host (see the file comment).
//!
//! @code
//! robotik::Pacer const watch{ robotik::Pacer::Mode::RealTime, 2.0 };  // 2x
//! robotik::Seconds const budget = robotik::allowedTime(watch, frame_time);
//! @endcode
// ****************************************************************************
struct Pacer
{
    // ------------------------------------------------------------------------
    //! Who sets the rhythm.
    // ------------------------------------------------------------------------
    enum class Mode : std::uint8_t
    {
        AsFastAsPossible, //!< No wait: headless runs, CI, RL training.
        RealTime,         //!< Simulated time follows the wall, times @ref factor.
        Hardware,         //!< The backend blocks at the period of its bus.
    };

    //! Who sets the rhythm.
    Mode mode = Mode::AsFastAsPossible;
    //! Simulated seconds per wall second in @c RealTime (1: real time).
    double factor = 1.0;
};

// ----------------------------------------------------------------------------
//! How much simulated time the host may run now.
//! @param p_pacer The pace.
//! @param p_wall Wall time since the last call.
//! @return @c RealTime: @p p_wall times the factor; @c Hardware: @p p_wall
//!   (the backend waits for its bus); @c AsFastAsPossible: no limit
//!   (infinity).
// ----------------------------------------------------------------------------
[[nodiscard]] inline Seconds allowedTime(Pacer const& p_pacer, Seconds p_wall)
{
    double const wall = p_wall.value() > 0.0 ? p_wall.value() : 0.0;
    switch (p_pacer.mode)
    {
        case Pacer::Mode::RealTime:
            return Seconds(wall * (p_pacer.factor > 0.0 ? p_pacer.factor : 0.0));
        case Pacer::Mode::Hardware:
            return Seconds(wall);
        case Pacer::Mode::AsFastAsPossible:
        default:
            return Seconds(std::numeric_limits<double>::infinity());
    }
}

} // namespace robotik
