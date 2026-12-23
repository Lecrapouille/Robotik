// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Existence.hpp
//! Tells how sure a robot is that a thing it tracks is there, from the
//! evidence of its sensors, without jumps: one bad image does not make a
//! sure object vanish, and one good image does not make a doubtful one
//! sure.
//!
//! Each piece of evidence is a number in [0, 1]: 1 for a detection, 0 for
//! an image that should have shown the thing and did not. The confidence
//! moves towards the evidence by an amount that grows with the time since
//! the last evidence (a low-pass filter). A hysteresis then decides if the
//! thing is confirmed: it enters above a high limit after a few detections,
//! and leaves only below a low limit. See the glossary:
//! doc/reference/glossary.md (Existence confidence).
//!
//! @par Contract
//! - Promises: @ref robotik::weigh allocates nothing, takes no lock and
//!   throws nothing. The confidence stays in [0, 1].
//! - Expects: evidence in [0, 1] and stamps that do not go back in time.
//! - Errors: an invalid input (evidence out of [0, 1] or not finite, a
//!   stamp older than the last one, a rule whose limits cross or whose
//!   times are not positive) leaves the
//!   state unchanged and the function returns @c false.
//! - Limits: no evidence means no change. The caller decides what counts
//!   as evidence: a thing out of the field of view, a camera off or an
//!   image not processed give none.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

#include <cstdint>

namespace robotik
{

// ****************************************************************************
//! The limits of the hysteresis and the speed of the filter.
//!
//! The defaults suit a detector at 10 Hz: one miss takes a confidence of
//! 0.9 to 0.74, it stays confirmed; five misses in a row (0.5 s)
//! take it below 0.35. Calibrate them for each detector and each class.
// ****************************************************************************
struct ExistenceRule
{
    //! Time constant of the filter: after this time of constant evidence,
    //! the confidence has made 63 % of the way to it.
    Seconds time_constant{ 0.45 };
    //! The confidence must reach this to confirm the thing.
    double enter = 0.75;
    //! The confidence must fall to this to drop the confirmation.
    double leave = 0.35;
    //! Number of detections (evidence above @ref leave) needed to confirm,
    //! counted since the confidence was last at or below @ref leave.
    std::uint32_t hits = 3U;
    //! A longer time between two pieces of evidence counts as this: a
    //! long time without evidence (out of view) is no evidence, and must
    //! not make the next piece weigh more. Two frames at 10 Hz.
    Seconds longest_gap{ 0.2 };
};

// ****************************************************************************
//! How sure a robot is that one thing is there.
//!
//! Why: a detector score jumps from image to image. A plan, a tree or a
//! person reading the beliefs needs a value that moves slowly and a yes or
//! no that does not flicker.
//!
//! How: with α = 1 - exp(-dt / τ), the confidence becomes
//! c = (1 - α) c + α s for an evidence s. Then @ref Existence::confirmed
//! becomes true when c ≥ enter after @ref ExistenceRule::hits detections,
//! and false when c ≤ leave.
//!
//! Guarantees: between the two limits, the confirmation does not change.
//! A first evidence counts as one time constant (α = 0.63). A gap longer
//! than @ref ExistenceRule::longest_gap counts as that gap: one miss after
//! a minute out of view moves a confidence of 0.9 to 0.58, not to 0.
//!
//! Why this choice: an exponential filter needs one number and works with
//! irregular images (a dropped frame only makes the next step larger). A
//! Bayes filter on the log odds would need a model of the detector that no
//! demo has.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::ExistenceRule const rule;
//! robotik::Existence cup;
//! robotik::weigh(cup, 1.0, 0.1_s, rule); // detected
//! robotik::weigh(cup, 0.0, 0.2_s, rule); // in view, not detected
//! bool const there = cup.confirmed;
//! @endcode
// ****************************************************************************
struct Existence
{
    //! Filtered confidence in [0, 1]; 0 before any evidence.
    double confidence = 0.0;
    //! Detections since the confidence was last at or below the low limit.
    std::uint32_t hits = 0U;
    //! True between the confirmation and the fall below the low limit.
    bool confirmed = false;
    //! Time of the last evidence; negative before any.
    Seconds stamp{ -1.0 };
};

// -----------------------------------------------------------------------------
//! Folds one piece of evidence into @p p_existence.
//! @param p_existence The state to change.
//! @param p_evidence 1 for a sure detection, the detector score for a less
//! sure one, 0 for a miss (the thing should have been seen).
//! @param p_stamp Time of the evidence; not older than the last one. Two
//! pieces of evidence at the same time: the second one changes nothing.
//! @param p_rule Limits and speed.
//! @return @c false, and @p p_existence unchanged, for an invalid input.
// -----------------------------------------------------------------------------
bool weigh(Existence& p_existence,
           double p_evidence,
           Seconds p_stamp,
           ExistenceRule const& p_rule) noexcept;

} // namespace robotik
