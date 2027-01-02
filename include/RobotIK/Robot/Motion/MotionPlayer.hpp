// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file MotionPlayer.hpp
//! Replays a planned move on the joints of a robot, one control step at a
//! time.
//!
//! Why apart from the planning: computing a smooth move takes time and
//! memory; playing it must not, because it runs at each control period. So
//! the move is planned before (@ref robotik::planJointMove, outside the
//! cycle) and the player only reads its table (doc/architecture/14-the-real-time-core.md).
//! When: a skill plans in its first tick, then plays at each tick. For a
//! list of saved targets, use @ref robotik::TrajectoryPlayer.
//!
//! @par Contract
//! - Promises: each @ref robotik::MotionPlayer::update gives every joint of
//!   the move its reference position and speed (@ref robotik::JointSet::follow),
//!   read from the table of the move: no search, no allocation. At the end
//!   the joints keep the last position, at zero speed.
//! - Expects: the move was planned for the joints of this robot (same
//!   number of joints).
//! - Errors: another skill holding a joint makes @c follow throw
//!   @c std::logic_error, as for @ref robotik::JointSet::moveTo.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Motion/Motion.hpp"

namespace robotik
{

class JointSet;

// ****************************************************************************
//! Plays a @ref Motion on the joints.
//!
//! Why a player and not @ref JointSet::moveTo: @c moveTo limits the speed
//! of the reference, so it lags behind a profile computed in advance. The
//! player sends the reference and its speed (track mode), so the joints do
//! the move that was planned.
//!
//! The player keeps the last commanded state (@ref state): the next
//! move can start from it, speed included, with no jolt.
//!
//! @code
//! robotik::MotionPlayer player;
//! player.start(motion);
//! // At each control step:
//! bool playing = player.update(joints, 0.004_s); // false: the move is over
//! @endcode
// ****************************************************************************
class MotionPlayer
{
public:

    // ------------------------------------------------------------------------
    //! Takes the memory of the state now, so that a move given later in the
    //! cycle (@ref replace) allocates nothing.
    //! @param p_joints Number of joints of the largest move.
    // ------------------------------------------------------------------------
    void reserve(std::size_t p_joints);

    // ------------------------------------------------------------------------
    //! Starts a move from its first row. A move already playing is
    //! replaced (plan the new one from @ref state to avoid a jolt). It
    //! takes the memory of the move: @ref update then allocates nothing.
    //! @param p_motion The planned move.
    // ------------------------------------------------------------------------
    void start(Motion p_motion);

    // ------------------------------------------------------------------------
    //! Starts a move as @ref start does, and gives back the move it replaces.
    //! Both are moved, not copied: in the cycle, a player of a sequence
    //! planned before (@ref TrajectoryPlayer) switches its moves without
    //! allocation, when they drive the same number of joints.
    //! @param p_motion The planned move.
    //! @return The move played before (empty when none).
    // ------------------------------------------------------------------------
    [[nodiscard]] Motion replace(Motion p_motion);

    // ------------------------------------------------------------------------
    //! Plays the same move again from its first row, without an allocation. The
    //! caller checks that the joints are there.
    // ------------------------------------------------------------------------
    void restart() noexcept;

    // ------------------------------------------------------------------------
    //! Advances the move by one step and commands the joints, without
    //! allocation: call it in the control cycle.
    //! @param p_joints Joints of the robot the move was planned for.
    //! @param p_dt Time since the last step.
    //! @return True while the move is not over; false once the joints have
    //!   their last reference, and when nothing is playing.
    // ------------------------------------------------------------------------
    bool update(JointSet& p_joints, Seconds p_dt);

    // ------------------------------------------------------------------------
    //! Stops at once: every joint of the move holds where it is now. For an emergency
    //! stop; a smooth stop is a planned move to zero speed.
    //! @param p_joints Joints of the robot.
    // ------------------------------------------------------------------------
    void stop(JointSet& p_joints);

    // ------------------------------------------------------------------------
    //! @return True between @ref start and the end of the move.
    // ------------------------------------------------------------------------
    [[nodiscard]] bool isPlaying() const
    {
        return m_playing;
    }

    // ------------------------------------------------------------------------
    //! @return Time since the start of the move.
    // ------------------------------------------------------------------------
    [[nodiscard]] Seconds time() const
    {
        return m_time;
    }

    // ------------------------------------------------------------------------
    //! @return The state last sent to the joints: the start of the next
    //!   move. Empty before the first @ref update.
    // ------------------------------------------------------------------------
    [[nodiscard]] MotionState const& state() const
    {
        return m_state;
    }

    // ------------------------------------------------------------------------
    //! @return The move being played, or the last one.
    // ------------------------------------------------------------------------
    [[nodiscard]] Motion const& motion() const
    {
        return m_motion;
    }

private:

    //! The move.
    Motion m_motion{};
    //! The state last sent.
    MotionState m_state{};
    //! Time since the start.
    Seconds m_time{ 0.0 };
    //! True while the move is not over.
    bool m_playing = false;
};

} // namespace robotik
