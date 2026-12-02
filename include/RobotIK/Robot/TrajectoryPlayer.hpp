// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file TrajectoryPlayer.hpp
/// Replays a @ref robotik::Trajectory on a robot: at each step it gives the
/// motors the next joint targets, so the robot goes through the waypoints
/// and starts and stops each move without a jerk. The teach pendant records
/// the trajectory; this class replays it, in the simulator or in a program.
///
/// @par Contract
/// - Promises: the player changes only the joint targets of the robot; it
///   never steps the physics. It finds the joints and the link once, when
///   it starts, not at each step.
/// - Expects: a @ref robotik::RobotRuntime steps after each @ref update,
///   and nothing else writes targets at the same time.
/// - Errors: a trajectory that does not fit the robot is refused by
///   @ref play and @ref goTo (@c false). A pose out of reach during the
///   replay stops it. @ref getError tells why.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Trajectory.hpp"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

class Robot;

// ****************************************************************************
/// Replays a joint or a cartesian trajectory on a robot.
///
/// Why: the teach pendant, a test and a program replay the same
/// @ref Trajectory the same way. The replay is apart from the recording, so
/// a trajectory read from a file plays like a taught one.
///
/// When: a program with its own loop, the simulator, a test. A mission
/// gives its motions to skills (the scheduler reserves the joints); this
/// class does not reserve them.
///
/// How: @ref play goes through all the waypoints (again and again with
/// @c loop), @ref goTo to one of them. Call @ref update at each step while
/// @ref isPlaying is true. Between two waypoints:
/// - a joint waypoint, or a cartesian one with @c Path::Joint: each joint
///   follows a quintic curve (zero speed and zero acceleration at both
///   ends), and all the joints arrive together;
/// - a cartesian waypoint with @c Path::Linear: the link follows the
///   straight line and the shortest turn, with the same quintic time law;
///   the inverse kinematics runs at each step.
///
/// The time of a move is the duration of the waypoint. Without one, it is
/// the time of the slowest joint at its speed limit (a quintic reaches 1.875
/// times its mean speed), or @ref DEFAULT_DURATION when no joint has a speed
/// limit; never less than @ref MIN_DURATION.
///
/// Limits: the poses of a cartesian trajectory must be in the robot base
/// frame (its @c frame is the robot id; @c Mission::requireTrajectory moves
/// them there). A linear move that goes near a singular posture can stop
/// when the inverse kinematics does not converge.
///
/// @code
/// robotik::TrajectoryPlayer player;
/// player.play(robot, pendant.getTrajectory(), false);
/// while (player.isPlaying()) {
///     player.update(robot, dt);   // next targets of the move
///     runtime.step(dt);           // the physics moves the arm
/// }
/// @endcode
// ****************************************************************************
class TrajectoryPlayer
{
public:

    /// Shortest move: a smaller duration is raised to this one.
    static constexpr Seconds MIN_DURATION{ 0.05 };
    /// Time of a move without duration when no joint has a speed limit.
    static constexpr Seconds DEFAULT_DURATION{ 2.0 };

    // -------------------------------------------------------------------------
    /// Goes through every waypoint, in order, starting from where the robot
    /// is commanded now.
    /// @param p_robot Robot to move.
    /// @param p_trajectory Waypoints; copied, so it can change after.
    /// @param p_loop After the last waypoint, go back to the first.
    /// @return False, with @ref getError, when the trajectory is empty or
    ///   does not fit the robot (unknown joint, link or frame).
    // -------------------------------------------------------------------------
    bool play(Robot& p_robot, Trajectory p_trajectory, bool p_loop);

    // -------------------------------------------------------------------------
    /// Goes to one waypoint only, then stops.
    /// @param p_robot Robot to move.
    /// @param p_trajectory Waypoints; copied.
    /// @param p_index Waypoint to reach.
    /// @return False, with @ref getError, for an index out of the list or a
    ///   trajectory that does not fit the robot.
    // -------------------------------------------------------------------------
    bool goTo(Robot& p_robot, Trajectory p_trajectory, std::size_t p_index);

    // -------------------------------------------------------------------------
    /// Gives the motors the targets of the next step. Does nothing when no
    /// replay runs.
    /// @param p_robot Robot given to @ref play or @ref goTo.
    /// @param p_dt Time of the step.
    // -------------------------------------------------------------------------
    void update(Robot& p_robot, Seconds p_dt);

    // -------------------------------------------------------------------------
    /// Stops at once: every joint holds where it is.
    /// @param p_robot Robot to stop.
    // -------------------------------------------------------------------------
    void stop(Robot& p_robot);

    // -------------------------------------------------------------------------
    /// @return True while a replay runs.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isPlaying() const
    {
        return m_playing;
    }

    // -------------------------------------------------------------------------
    /// @return Index of the waypoint the robot goes to, or -1 when no replay
    ///   runs.
    // -------------------------------------------------------------------------
    [[nodiscard]] int getTargetIndex() const
    {
        return m_playing ? m_cursor : -1;
    }

    // -------------------------------------------------------------------------
    /// @return Why the last command failed or the replay stopped; empty
    ///   after a command that worked.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getError() const
    {
        return m_error;
    }

private:

    // -------------------------------------------------------------------------
    /// Smooth curve from 0 to 1 that starts and ends at zero speed and zero
    /// acceleration (a polynomial of degree 5, "quintic").
    // -------------------------------------------------------------------------
    [[nodiscard]] static double quintic(double p_tau);

    // -------------------------------------------------------------------------
    /// Checks the trajectory, finds the joints and the link once.
    // -------------------------------------------------------------------------
    bool prepare(Robot const& p_robot, Trajectory p_trajectory);

    // -------------------------------------------------------------------------
    /// Starts the move to waypoint @ref m_cursor; false stops the replay.
    // -------------------------------------------------------------------------
    bool begin(Robot const& p_robot);

    // -------------------------------------------------------------------------
    /// Joint targets now (where the commanded joints are going).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<double> command(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    /// Inverse kinematics from a joint vector; false when it fails.
    // -------------------------------------------------------------------------
    bool solve(Robot const& p_robot,
               Pose const& p_pose,
               std::vector<double> const& p_from,
               std::vector<double>& p_result) const;

    // -------------------------------------------------------------------------
    /// Duration of a move from @ref m_start to @ref m_goal.
    // -------------------------------------------------------------------------
    [[nodiscard]] Seconds durationOf(Robot const& p_robot,
                                     std::optional<Seconds> p_asked) const;

    // -------------------------------------------------------------------------
    /// Sends targets, inside the joint limits.
    // -------------------------------------------------------------------------
    static void apply(Robot& p_robot, std::vector<double> const& p_positions);

    // -------------------------------------------------------------------------
    /// Ends the replay with an error.
    // -------------------------------------------------------------------------
    void fail(std::string p_error);

private:

    /// The trajectory being played.
    Trajectory m_trajectory;
    /// Joint values of each joint waypoint, found once, by joint id.
    std::vector<std::vector<std::pair<JointId, double>>> m_targets;
    /// Seed of each cartesian waypoint by joint id (empty: none).
    std::vector<std::vector<std::pair<JointId, double>>> m_seeds;
    /// Link moved by a cartesian trajectory.
    std::string m_link;
    /// Joints at the start of the move.
    std::vector<double> m_start;
    /// Joints at the end of the move.
    std::vector<double> m_goal;
    /// Link at the start of a linear move.
    Pose m_from{};
    /// Link at the end of a linear move.
    Pose m_to{};
    /// The current move follows a straight line of the link.
    bool m_linear = false;
    /// Time since the start of the move (s).
    Seconds m_time{ 0.0 };
    /// Duration of the move (s).
    Seconds m_duration{ 0.0 };
    /// A replay runs.
    bool m_playing = false;
    /// The replay goes through all the waypoints (@ref play), not one
    /// (@ref goTo).
    bool m_sequence = false;
    /// After the last waypoint, go back to the first.
    bool m_loop = false;
    /// Waypoint the robot goes to, or -1.
    int m_cursor = -1;
    /// Why the last command failed (see @ref getError).
    std::string m_error;
};

} // namespace robotik
