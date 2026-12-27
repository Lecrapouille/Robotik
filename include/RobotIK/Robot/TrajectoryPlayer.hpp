// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TrajectoryPlayer.hpp
//! Moves a robot through a list of saved targets. Each update sends the next
//! joint commands. Each move starts and ends with zero speed and acceleration.
//! The list can come from the teach pendant or a file.
//!
//! @par Contract
//! - Promises: the player changes only the joint targets of the robot; it
//!   never steps the physics. It finds the joints and the link once, when
//!   it starts, not at each step.
//! - Expects: a @ref robotik::RobotRuntime steps after each @ref update,
//!   and nothing else writes targets at the same time.
//! - Errors: a trajectory that does not fit the robot, or a waypoint out of
//!   reach, is refused by @ref play and @ref goTo (@c false) before the
//!   robot moves. @ref getError tells why.
//! - Real time: @ref play and @ref goTo plan every move (they allocate);
//!   @ref update only plays them and switches from one to the next, without
//!   allocation.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Motion/MotionPlayer.hpp"
#include "RobotIK/Robot/Trajectory.hpp"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Robot;

// ****************************************************************************
//! Replays a joint or a cartesian trajectory on a robot.
//!
//! Why: the teach pendant, a test and a program replay the same
//! @ref Trajectory the same way. The replay is apart from the recording, so
//! a trajectory read from a file plays like a taught one.
//!
//! When: a program with its own loop, the simulator, a test. A mission
//! gives its motions to skills (the scheduler reserves the joints); this
//! class does not reserve them.
//!
//! @ref play visits every waypoint; @c loop repeats the list. @ref goTo visits
//! one waypoint. Call @ref update at each step while @ref isPlaying is true.
//! A move to a joint waypoint, or to a cartesian waypoint with
//! @c Path::Joint, is a joint move (MoveJ, @ref planJointMove): planned
//! once under the speed, acceleration and jerk limits of each joint, all
//! joints arriving together at zero speed, played by a @ref MotionPlayer.
//! A waypoint duration makes the move last at least that long. Every move
//! lasts at least @ref MIN_DURATION.
//!
//! For @c Path::Linear, the selected part follows a straight line and the
//! shorter rotation (MoveL, @ref planLinearMove): the whole line is planned
//! before the move, so it cannot fail on the way; a line that cannot be
//! done (out of reach, through a singular posture) stops the replay at its
//! start, with @ref getError.
//!
//! Limits: the poses of a cartesian trajectory must be in the robot base
//! frame (its @c frame is the robot id; @c Mission::requireTrajectory moves
//! them there). A linear move that goes near a singular posture can stop
//! when the inverse kinematics does not converge.
//!
//! @code
//! robotik::TrajectoryPlayer player;
//! player.play(robot, pendant.getTrajectory(), false);
//! while (player.isPlaying()) {
//!     player.update(robot, dt);   // next targets of the move
//!     runtime.step(dt);           // the physics moves the arm
//! }
//! @endcode
// ****************************************************************************
class TrajectoryPlayer
{
public:

    //! Shortest move: a smaller duration is raised to this one.
    static constexpr Seconds MIN_DURATION{ 0.05 };

    // -------------------------------------------------------------------------
    //! Goes through every waypoint, in order, starting from where the robot
    //! is commanded now. Plans every move now, each from the end of the one
    //! before.
    //! @param p_robot Robot to move.
    //! @param p_trajectory Waypoints; copied, so it can change after.
    //! @param p_loop After the last waypoint, go back to the first.
    //! @return False, with @ref getError, when the trajectory is empty or
    //!   does not fit the robot (unknown joint, link or frame), or a move
    //!   cannot be planned (a pose out of reach); the robot does not move.
    // -------------------------------------------------------------------------
    bool play(Robot& p_robot, Trajectory p_trajectory, bool p_loop);

    // -------------------------------------------------------------------------
    //! Goes to one waypoint only, then stops.
    //! @param p_robot Robot to move.
    //! @param p_trajectory Waypoints; copied.
    //! @param p_index Waypoint to reach.
    //! @return False, with @ref getError, for an index out of the list or a
    //!   trajectory that does not fit the robot.
    // -------------------------------------------------------------------------
    bool goTo(Robot& p_robot, Trajectory p_trajectory, std::size_t p_index);

    // -------------------------------------------------------------------------
    //! Gives the motors the targets of the next step. Does nothing when no
    //! replay runs.
    //! @param p_robot Robot given to @ref play or @ref goTo.
    //! @param p_dt Time of the step.
    // -------------------------------------------------------------------------
    void update(Robot& p_robot, Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Stops at once: every joint holds where it is.
    //! @param p_robot Robot to stop.
    // -------------------------------------------------------------------------
    void stop(Robot& p_robot);

    // -------------------------------------------------------------------------
    //! @return True while a replay runs.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isPlaying() const
    {
        return m_playing;
    }

    // -------------------------------------------------------------------------
    //! @return Index of the waypoint the robot goes to, or -1 when no replay
    //!   runs.
    // -------------------------------------------------------------------------
    [[nodiscard]] int getTargetIndex() const
    {
        return m_playing ? m_cursor : -1;
    }

    // -------------------------------------------------------------------------
    //! @return Why the last command failed or the replay stopped; empty
    //!   after a command that worked.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getError() const
    {
        return m_error;
    }

private:

    // -------------------------------------------------------------------------
    //! Checks the trajectory, finds the joints and the link once.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> prepare(Robot const& p_robot,
                                       Trajectory p_trajectory);

    // -------------------------------------------------------------------------
    //! Plans the move to waypoint @p p_index from the joints @p p_from (every
    //! joint, by id). On success @p p_from becomes the end of the move.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Motion> plan(Robot const& p_robot,
                                      std::size_t p_index,
                                      std::vector<double>& p_from) const;

    // -------------------------------------------------------------------------
    //! Plans the moves to the waypoints of @p p_order, then starts the first;
    //! an error when one cannot be planned.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> planMoves(Robot const& p_robot,
                                         std::vector<std::size_t> p_order);

    // -------------------------------------------------------------------------
    //! Joint targets now (where the commanded joints are going).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<double> command(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    //! Inverse kinematics from a joint vector; false when it fails.
    // -------------------------------------------------------------------------
    bool solve(Robot const& p_robot,
               Pose const& p_pose,
               std::vector<double> const& p_from,
               std::vector<double>& p_result) const;

    // -------------------------------------------------------------------------
    //! The replay runs when it is ready; it keeps the error otherwise.
    //! @return True when it runs.
    // -------------------------------------------------------------------------
    bool start(Result<void> const& p_ready);

private:

    //! The trajectory being played.
    Trajectory m_trajectory;
    //! Joint values of each joint waypoint, found once, by joint id.
    std::vector<std::vector<std::pair<JointId, double>>> m_targets;
    //! Seed of each cartesian waypoint by joint id (empty: none).
    std::vector<std::vector<std::pair<JointId, double>>> m_seeds;
    //! Link moved by a cartesian trajectory.
    std::string m_link;
    //! The moves of the replay, planned by @ref play or @ref goTo, in the
    //! order they play. The one playing is in @ref m_player (its place here
    //! is empty until the next switch).
    std::vector<Motion> m_moves;
    //! The waypoint each move goes to.
    std::vector<std::size_t> m_order;
    //! The move playing, in @ref m_moves.
    std::size_t m_move = 0;
    //! Plays the move to the current waypoint.
    MotionPlayer m_player;
    //! Time since the start of the move (s).
    Seconds m_time{ 0.0 };
    //! A replay runs.
    bool m_playing = false;
    //! The replay goes through all the waypoints (@ref play), not one
    //! (@ref goTo).
    bool m_sequence = false;
    //! After the last waypoint, go back to the first.
    bool m_loop = false;
    //! Waypoint the robot goes to, or -1.
    int m_cursor = -1;
    //! Why the last command failed (see @ref getError).
    std::string m_error;
};

} // namespace robotik
