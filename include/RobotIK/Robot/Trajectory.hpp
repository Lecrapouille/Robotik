// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Trajectory.hpp
//! Describes saved target positions and the order in which the robot must reach
//! them. Each target is a waypoint; the ordered list is a trajectory. See
//! doc/concepts/07-waypoints-and-trajectories.md.
//! @ref robotik::TrajectoryPlayer replays them. The page
//! doc/concepts/07-waypoints-and-trajectories.md explains the words.
//!
//! A waypoint is a target to reach, with a name and, if you want, the time
//! to reach it. A trajectory is an ordered list of waypoints of one kind:
//! - a joint waypoint gives the value of joints: it keeps the shape of the
//!   robot (elbow up);
//! - a cartesian waypoint gives the pose of a link in a frame: the
//!   inverse kinematics finds the joints when the robot goes there.
//!
//! @par Contract
//! - Promises: plain data; the free functions do not change the robot.
//!   @ref toCartesian always works for known names, @ref toJoint fails
//!   with the index of the first pose out of reach.
//! - Expects: a joint name of a @ref JointPosture is a joint of the robot
//!   that plays it (checked when it plays or converts).
//! - Errors: the conversions return a @ref Result.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Joints.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace robotik
{

class Robot;

// ****************************************************************************
//! A target of joint values: the robot goes there with every named joint at
//! its value, and keeps the shape it had when it was taught.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::JointWaypoint const up{ "up",
//!     { .angles = { { "joint2", 0.3_rad } } }, 2.0_s };
//! @endcode
// ****************************************************************************
struct JointWaypoint
{
    //! Name shown to the operator ("above", "wp 2"); may be empty.
    std::string label;
    //! Value of each named joint. A joint not named keeps the value it has
    //! at the waypoint before.
    JointPosture posture;
    //! Time to come here from the waypoint before; none: the player
    //! computes it from the speed limits of the joints.
    std::optional<Seconds> duration;
};

// ****************************************************************************
//! A target pose of a link: where the tool must be, not how the arm must
//! bend. The inverse kinematics finds the joints.
//!
//! @code
//! robotik::CartesianWaypoint const dot{ "dot",
//!     robotik::Pose{ { 0.4, 0.0, 0.3 }, robotik::Quaternion{} } };
//! @endcode
// ****************************************************************************
struct CartesianWaypoint
{
    //! Name shown to the operator; may be empty.
    std::string label;
    //! Pose of @ref CartesianTrajectory::tool_frame in
    //! @ref CartesianTrajectory::frame.
    Pose pose;
    //! Posture where the inverse kinematics starts: the solution keeps its
    //! shape (elbow up). None: the search starts where the robot is.
    std::optional<JointPosture> seed;
    //! Time to come here from the waypoint before; none: computed by the
    //! player.
    std::optional<Seconds> duration;
};

// ****************************************************************************
//! An ordered list of joint waypoints. The teach pendant records one; a
//! replay goes exactly where the operator saw the robot.
//!
//! @code
//! robotik::JointTrajectory const taught = pendant.getTrajectory();
//! player.play(robot, taught, false);
//! @endcode
// ****************************************************************************
struct JointTrajectory
{
    //! Waypoints, in the order of the replay.
    std::vector<JointWaypoint> waypoints;
};

// ****************************************************************************
//! An ordered list of poses of one link, in one frame. A painter stroke, the
//! path of a drill.
//!
//! @code
//! robotik::CartesianTrajectory stroke;
//! stroke.frame = robot.getId();       // poses in the robot base frame
//! stroke.path = robotik::CartesianTrajectory::Path::Linear;
//! stroke.waypoints.push_back({ "start", start });
//! @endcode
// ****************************************************************************
struct CartesianTrajectory
{
    // ------------------------------------------------------------------------
    //! How the link goes from one waypoint to the next.
    // ------------------------------------------------------------------------
    enum class Path : std::uint8_t
    {
        //! The joints move together on a smooth curve; the link does not
        //! follow a straight line. Always possible between two reachable
        //! poses.
        Joint,
        //! The link follows the straight line (and the shortest turn): a
        //! stroke, a weld. The inverse kinematics runs at each step and can
        //! fail on the way.
        Linear,
    };

    //! Frame of the poses: an entity or @c entity.link of the world, the id
    //! of the robot for its base frame, empty for the world frame.
    std::string frame;
    //! Link of the robot that goes to the poses; empty: the work frame of
    //! the robot (@ref Robot::getTool).
    std::string tool_frame;
    //! How the link goes between the waypoints.
    Path path = Path::Joint;
    //! Waypoints, in the order of the replay.
    std::vector<CartesianWaypoint> waypoints;
};

// ****************************************************************************
//! A joint or a cartesian trajectory: the two kinds are not mixed in one
//! list. Use @c std::get_if to know which one it is.
//!
//! @code
//! if (auto const* path = std::get_if<robotik::CartesianTrajectory>(&t))
//!     draw(robotik::toPoses(*path));
//! @endcode
// ****************************************************************************
using Trajectory = std::variant<JointTrajectory, CartesianTrajectory>;

// ----------------------------------------------------------------------------
//! @return The number of waypoints, of either kind.
// ----------------------------------------------------------------------------
[[nodiscard]] std::size_t countWaypoints(Trajectory const& p_trajectory);

// ----------------------------------------------------------------------------
//! @return The poses of the waypoints, in order (a path to draw or to give
//!   to a skill).
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<Pose>
toPoses(CartesianTrajectory const& p_trajectory);

// ----------------------------------------------------------------------------
//! @return The measured value of every joint of the robot.
// ----------------------------------------------------------------------------
[[nodiscard]] JointPosture measurePosture(Robot const& p_robot);

// ----------------------------------------------------------------------------
//! Where a link is at each joint waypoint (forward kinematics). The robot
//! does not move. Each cartesian waypoint keeps the posture as its
//! @ref CartesianWaypoint::seed, so @ref toJoint finds the same shape again.
//! @param p_robot Robot of the postures.
//! @param p_trajectory Joint waypoints.
//! @param p_tool_frame Link; empty: the work frame of the robot.
//! @return Poses in the robot base frame (@c frame is the robot id), or an
//!   error that names an unknown joint or link.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<CartesianTrajectory>
toCartesian(Robot const& p_robot,
            JointTrajectory const& p_trajectory,
            std::string const& p_tool_frame = {});

// ----------------------------------------------------------------------------
//! The joint values that put the link at each pose (inverse kinematics).
//! Each search starts from the seed of the waypoint, else from the
//! solution of the waypoint before, else from the measured joints.
//! @param p_robot Robot that goes to the poses.
//! @param p_trajectory Poses in the robot base frame: its @c frame is the
//!   robot id (use @ref Mission::requireTrajectory to move the poses of a
//!   world frame there).
//! @return One joint waypoint per pose, same labels and durations, or an
//!   error that names the first pose out of reach.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<JointTrajectory>
toJoint(Robot const& p_robot, CartesianTrajectory const& p_trajectory);

} // namespace robotik
