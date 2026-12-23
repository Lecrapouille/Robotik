// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Mobility/WheelLayout.hpp"

#include <cmath>
#include <numbers>

// Planar pose of the robot base in the map.
struct Pose2
{
    robotik::Length x{ 0.0 };
    robotik::Length y{ 0.0 };
    robotik::Radians yaw{ 0.0 };
};

// Sizes of diff_drive_robot.urdf that the camera geometry needs. The wheels
// are in the robot file (robotik.robots.generic.diffdrive.diff_drive_base).
// Base frame origin above the floor (m).
constexpr double BASE_HEIGHT_M = 0.075;
// Axle midpoint along the base X axis (m).
constexpr double AXLE_M = -0.15;

// The planar part of a pose of the base.
inline Pose2 toPose2(robotik::Pose const& p_pose)
{
    return { robotik::Length(p_pose.position.x),
             robotik::Length(p_pose.position.y),
             robotik::yaw(p_pose.rotation) };
}

// The pose of the base at its height above the floor.
inline robotik::Pose toPose(Pose2 const& p_pose)
{
    return { { p_pose.x.value(), p_pose.y.value(), BASE_HEIGHT_M },
             robotik::Quaternion::fromAngleAxis(p_pose.yaw,
                                                { 0.0, 0.0, 1.0 }) };
}

// Pose after @p p_dt at a constant velocity of the base (exact arc).
inline Pose2 integrate(Pose2 const& p_pose,
                       robotik::PlanarVelocity const& p_velocity,
                       robotik::Seconds p_dt)
{
    return toPose2(robotik::integrate(toPose(p_pose), p_velocity, p_dt));
}
