// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file JointMover.hpp
//! Moves some joints to a goal, again and again, without a new reservation of
//! memory at each move.
//!
//! @ref robotik::planJointMove makes a new table for each move, and a table
//! needs memory. To ask the system for memory takes a time that nobody knows:
//! the first step of a movement is then late. Here the memory is taken once,
//! before the first move, and each move uses it again.
//!
//! @par Contract
//! - Promises: after @ref robotik::JointMover::prepare, @c start, @c update and
//!   @c stop allocate nothing. The move is the one of
//!   @ref robotik::planJointMove: same limits, same arrival together.
//! - Expects: the joints are those of one robot, the same at each call.
//! - Errors: @c start answers why a goal cannot be reached, and the joints keep
//!   their command. This answer is a text: it allocates.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/JointTypes.hpp"

#include <memory>
#include <span>
#include <vector>

namespace robotik
{

class JointSet;

// ****************************************************************************
//! Plans and plays joint moves (MoveJ) of the same joints.
//!
//! When: a skill that does the same kind of move many times. For one move
//! planned in advance, or a straight line, use a @ref Motion and a
//! @ref MotionPlayer: their table can be read before the robot moves.
//!
//! How: the time law (Ruckig) is asked at each step for the state of this
//! instant. There is no table.
//!
//! Limits: to plan a move still takes some microseconds per joint, in the step
//! of @ref start.
//!
//! @code
//! robotik::JointMover mover;
//! robotik::require(mover.prepare(joints, { shoulder.id(), elbow.id() })); // once
//! if (auto const started = mover.start(joints, goal); !started)
//!     return fail("no_plan", started.error());
//! // At each step:
//! bool const moving = mover.update(joints, p_dt);
//! @endcode
// ****************************************************************************
class JointMover
{
public:

    JointMover();
    ~JointMover();
    JointMover(JointMover&&) noexcept;
    JointMover& operator=(JointMover&&) noexcept;

    // ------------------------------------------------------------------------
    //! Takes the memory for the moves of these joints. A move that plays is
    //! forgotten. Not for the control cycle.
    //! @param p_joints Joints of the robot.
    //! @param p_ids Joints of the moves, without repeat; one at least.
    //! @return Which joint does not exist or is there two times; nothing is then
    //!   prepared.
    // ------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(JointSet const& p_joints,
                                       std::vector<JointId> p_ids);

    // ------------------------------------------------------------------------
    //! Plans a move from the state the joints are commanded to now, speed
    //! included, and starts it: a move that plays is continued without a jolt.
    //! @param p_joints Joints of the robot.
    //! @param p_goal One position per joint of @ref ids (rad or m).
    //! @param p_speed_scale Fraction of the limits used
    //!   (@ref MotionLimits::speed_scale).
    //! @return Why the goal is refused, as @ref planJointMove.
    // ------------------------------------------------------------------------
    [[nodiscard]] Result<void> start(JointSet const& p_joints,
                                     std::span<double const> p_goal,
                                     double p_speed_scale = 1.0);

    // ------------------------------------------------------------------------
    //! Advances the move by one step and commands the joints.
    //! @param p_joints Joints of the robot.
    //! @param p_dt Time since the last step.
    //! @return True while the move is not over.
    // ------------------------------------------------------------------------
    bool update(JointSet& p_joints, Seconds p_dt);

    // ------------------------------------------------------------------------
    //! Stops at once: every joint holds where it is.
    //! @param p_joints Joints of the robot.
    // ------------------------------------------------------------------------
    void stop(JointSet& p_joints);

    //! @return The joints of the moves; empty before @ref prepare.
    [[nodiscard]] std::span<JointId const> ids() const;

    //! @return Where the last move ends, one position per joint of @ref ids: a
    //!   wheel takes the shorter way round.
    [[nodiscard]] std::span<double const> goal() const;

private:

    //! The time law and its memory: no library in this header.
    struct Plan;

    std::unique_ptr<Plan> m_plan;
};

} // namespace robotik
