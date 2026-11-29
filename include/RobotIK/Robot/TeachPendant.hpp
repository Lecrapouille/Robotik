// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file TeachPendant.hpp
/// A virtual teach pendant: the hand-held box that an operator uses to move
/// a robot by small steps and save the positions that the robot must go to,
/// as a @ref robotik::JointTrajectory. A @ref robotik::TrajectoryPlayer
/// replays it. The page doc/concepts/07-teach-pendant.md explains the words
/// (jog, waypoint, smooth move) for a reader who never used a robot.
///
/// The pendant gives the motors the joint positions to reach (the
/// targets). It does not move the arm itself: the arm moves when the
/// simulation (or the real robot) steps.
///
/// @par Contract
/// - Promises: the pendant changes only the joint targets of the robot; it
///   never steps the physics and never changes the robot model.
/// - Expects: a @ref robotik::RobotRuntime steps after each command, and
///   nothing else (a mission, a behavior tree) writes targets at the same
///   time.
/// - Errors: a command that cannot be done returns @c false, keeps the
///   targets as they were and tells why in @ref TeachPendant::getError.
#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Trajectory.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
/// Teach a robot a motion by hand: jog it, record the good positions.
///
/// Why: on a factory floor, an operator does not write code to give a path
/// to an arm. They push the arm step by step with the buttons of a teach
/// pendant, save the good positions, and the robot replays them. This class
/// gives the same tool in the simulator, so that you can make a motion
/// before you write a skill, or check that a robot can reach a place.
///
/// When: use it for manual work (the Teach Pendant panel of the simulator,
/// a quick test). A mission uses skills and trajectories, not this class.
///
/// How: there are two kinds of command.
/// - Jog: move by a small step. @ref jogJoint turns (or slides) one joint;
///   @ref jogTool moves the tool in a straight line or turns it, and finds
///   the joint angles that put it there (inverse kinematics, see
///   doc/reference/glossary.md).
/// - Record: @ref record saves where every joint is now, as a
///   @ref JointWaypoint at the end of @ref getTrajectory.
///
/// The replay is not here: give @ref getTrajectory to a
/// @ref TrajectoryPlayer, or save it in a @c x.trajectory.yaml file
/// (@c saveTrajectory, Package layer) for a scenario.
///
/// Why joint waypoints: an arm can put its tool at the same place with
/// different shapes (elbow up, elbow down). The joint values say which
/// shape, so the replay goes exactly where the operator saw the robot. The
/// pose of the tool is computed from them when you need it
/// (@ref toCartesian).
///
/// Limits: pause the mission of the scenario before you jog: if not, the
/// mission writes its own targets at the next step and the arm does not
/// obey you.
///
/// @code
/// using namespace robotik::literals; // 0.01_m, 0.2_rad, 2.0_s
/// robotik::TeachPendant pendant;
/// // The operator lifts the tool by 1 cm and saves this position.
/// pendant.jogTool(robot, { 0.0_m, 0.0_m, 0.01_m },
///                 robotik::Vector3rad::ZERO);
/// pendant.record(robot, "above", 2.0_s); // reached in 2 s during replay
/// // They turn the last joint (the wrist) by 0.2 rad and save it too.
/// pendant.jogJoint(robot, wrist, 0.2_rad);
/// pendant.record(robot, "turned", 1.0_s);
/// // The robot replays the two positions, again and again.
/// robotik::TrajectoryPlayer player;
/// player.play(robot, pendant.getTrajectory(), true);
/// while (player.isPlaying()) {
///     player.update(robot, dt);    // next targets of the move
///     runtime.step(dt);            // the physics moves the arm
/// }
/// @endcode
// ****************************************************************************
class TeachPendant
{
public:

    // -------------------------------------------------------------------------
    /// Turns (or slides) one joint by a small step, like the + and - keys of
    /// a real pendant. The value stays inside the limits of the joint.
    /// @param p_robot Robot to move.
    /// @param p_joint Joint that turns (`joints.requireRevolute("joint6")`).
    /// @param p_delta Turn; 0.01 to 0.1 rad is usual. Negative goes the
    ///   other way.
    /// @return False when @p_joint is not a joint of @p_robot.
    // -------------------------------------------------------------------------
    bool jogJoint(Robot& p_robot, Revolute p_joint, Radians p_delta);

    // -------------------------------------------------------------------------
    /// Slides one joint (a linear axis, a gripper finger) by a small step;
    /// the same rules as the turning version above.
    /// @param p_robot Robot to move.
    /// @param p_joint Joint that slides (`joints.requirePrismatic("x")`).
    /// @param p_delta Step; 1 mm to 5 cm is usual. Negative goes back.
    /// @return False when @p_joint is not a joint of @p_robot.
    // -------------------------------------------------------------------------
    bool jogJoint(Robot& p_robot, Prismatic p_joint, Length p_delta);

    // -------------------------------------------------------------------------
    /// Moves or turns the chosen link (the tool by default) by a small step,
    /// along the axes of the robot base, and finds the joint values that put
    /// it there (see @ref getJogGoal).
    /// @param p_robot Robot to move.
    /// @param p_translation Step along X, Y, Z; 1 mm to 5 cm is usual.
    /// @param p_rotation Turn about X, Y, Z; 0.01 to 0.3 rad is usual.
    /// @return False when there is no link to move, when its joints cannot
    ///   go in this direction, or when the place is out of reach.
    // -------------------------------------------------------------------------
    bool jogTool(Robot& p_robot,
                 Vector3m const& p_translation,
                 Vector3rad const& p_rotation);

    // -------------------------------------------------------------------------
    /// Saves where the robot is now, at the end of the trajectory. It saves
    /// the measured value of every joint (where the arm really is), not the
    /// targets: wait until the arm has stopped after a jog.
    /// @param p_robot Robot to read.
    /// @param p_label Name shown to the operator; empty gives "wp N".
    /// @param p_duration Time the replay takes to come to this waypoint;
    ///   none: the player computes it from the speed limits of the joints.
    /// @return The index of the new waypoint.
    // -------------------------------------------------------------------------
    std::size_t record(Robot const& p_robot,
                       std::string p_label,
                       std::optional<Seconds> p_duration = std::nullopt);

    // -------------------------------------------------------------------------
    /// Removes one waypoint; the next ones move up by one.
    /// @param p_index Index of the waypoint; out of range does nothing.
    // -------------------------------------------------------------------------
    void erase(std::size_t p_index);

    /// Removes every waypoint.
    void clear();

    // -------------------------------------------------------------------------
    /// Chooses the part of the robot that @ref jogTool moves. By default it is the tool, but it can be any link:
    /// the foot of a walking robot, the elbow of an arm.
    /// @param p_frame Name of a link of the robot. Empty: go back to the
    ///   tool (@ref Robot::getTool).
    // -------------------------------------------------------------------------
    void setFrame(std::string p_frame)
    {
        m_frame = std::move(p_frame);
    }

    // -------------------------------------------------------------------------
    /// @param p_robot Robot driven by the pendant (it gives the tool name).
    /// @return The name of the link moved by @ref jogTool; empty when no
    ///   link was chosen and the robot has no tool.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getFrame(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    /// Tells in which directions @ref jogTool can move the chosen link now,
    /// so that a panel greys out the buttons that cannot work. The base of
    /// an arm turns about Z only; a link with no joint above it cannot move.
    /// @param p_robot Robot driven by the pendant.
    /// @return Six flags: move along X, Y, Z of the robot base, then turn
    ///   about X, Y, Z. All false when there is no link to move.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::array<bool, 6> getJogAxes(Robot const& p_robot) const;

    // -------------------------------------------------------------------------
    /// Tells what @ref jogTool asks the inverse kinematics to keep. A link
    /// with six joints or more above it (the tool of an arm) can keep both
    /// its place and its orientation, so a straight move does not turn it.
    /// A link with fewer joints (an elbow, a knee) cannot: only what the jog
    /// changes is asked, the place for a move, the orientation for a turn.
    /// @param p_robot Robot driven by the pendant.
    /// @param p_rotation True for a turn, false for a straight move.
    /// @return What the inverse kinematics must reach.
    // -------------------------------------------------------------------------
    [[nodiscard]] IkGoal getJogGoal(Robot const& p_robot,
                                    bool p_rotation) const;

    // -------------------------------------------------------------------------
    /// @return The recorded waypoints, in the order of replay.
    // -------------------------------------------------------------------------
    [[nodiscard]] JointTrajectory const& getTrajectory() const
    {
        return m_trajectory;
    }

    // -------------------------------------------------------------------------
    /// @return A sentence for the operator that says why the last command
    ///   returned false; empty after a command that worked.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getError() const
    {
        return m_error;
    }

private:

    /// Writes joint targets inside the joint limits.
    static void apply(Robot& p_robot, std::vector<double> const& p_positions);

    /// Recorded waypoints.
    JointTrajectory m_trajectory;
    /// Link chosen by @ref setFrame; empty for the tool.
    std::string m_frame;
    /// Why the last command failed.
    std::string m_error;
};

} // namespace robotik
