// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

/// @file Math.hpp
/// Names the units, positions and rotations used by RobotIK.
///
/// The quantity types come from the units library used by Compages, so a
/// robot and its picture use the same units. This header gives them short
/// names and groups the three quantities of a planar velocity command.
///
/// A unit is part of the type: a duration cannot be added to a length, and
/// a function asking for an angle cannot be given metres by mistake.
///
/// @code
/// robotik::Seconds const dt(0.01);
/// robotik::Pose tool;
/// tool.position = robotik::Vector3(0.3, 0.0, 0.2);
/// tool.rotation = robotik::Quaternion::fromRpy(robotik::Radians(0.0),
///                                              robotik::Radians(1.5708),
///                                              robotik::Radians(0.0));
/// double const heading = robotik::yaw(tool.rotation).value();
/// double const reach = robotik::norm(tool.position);
/// robotik::Length const gap = robotik::distance(tool, robotik::Pose{});
/// @endcode
///
/// @par Contract
/// - Promises: every quantity has its unit in its type; @c Pose is a position
///   in metres plus a unit quaternion (w, x, y, z).
/// - Expects: Z up, metres, radians (see doc/reference/glossary.md, "Frame").
#pragma once

#include "Compages/Core/Pose.hpp"
#include "Compages/Core/Units.hpp"

namespace robotik
{

using compages::si::AngularAcceleration; ///< Turn acceleration (rad/s²).
using compages::si::AngularVelocity;     ///< Turn rate (rad/s).
using compages::si::Force;               ///< Force (N).
using compages::si::Length;              ///< Distance (m).
using compages::si::LinearVelocity;      ///< Speed (m/s).
using compages::si::Radians;             ///< Angle (rad).
using compages::si::Seconds;             ///< Duration (s).
using compages::si::Torque;              ///< Torque (N.m).

using Lengthf =
    ::units::unit_t<::units::length::meters, float>; ///< Float distance buffer.
using Mass = ::units::mass::kilogram_t;              ///< Mass (kg).
using Frequency = ::units::frequency::hertz_t; ///< Cycles per second (Hz).
using LinearAcceleration = ::units::acceleration::meters_per_second_squared_t;
using MomentOfInertia = ::units::unit_t<
    ::units::compound_unit<::units::mass::kilograms,
                           ::units::squared<::units::length::meters>>>;

// ****************************************************************************
/// Velocity command on a floor plane, expressed in the robot base frame.
/// Keeping the turn rate separate prevents treating it as a linear speed.
/// @code
/// robotik::PlanarVelocity command{ LinearVelocity(0.3), LinearVelocity(0.0),
///                                  AngularVelocity(0.5) };
/// @endcode
// ****************************************************************************
struct PlanarVelocity
{
    LinearVelocity forward{}; ///< Speed along base X.
    LinearVelocity lateral{}; ///< Speed along base Y.
    AngularVelocity yaw{};    ///< Turn rate about base Z.
};

/// Position (m) or direction, in double precision.
using Vector3 = compages::Vector3g;
/// A move along X, Y, Z with its unit: `Vector3m(0.0_m, 0.0_m, 0.01_m)`.
using Vector3m = compages::Vector3m;
/// Three turns about X, Y, Z with their unit (rad).
using Vector3rad = compages::Vector<Radians, 3u>;
/// Rotation as a unit quaternion (w, x, y, z).
using Quaternion = compages::Quatd;
/// Where a frame is and how it is turned, in its parent frame (position in m).
using Pose = compages::Posed;

using compages::yaw;          ///< Heading about Z of a rotation.
using compages::vector::norm; ///< Length of a vector.

// ----------------------------------------------------------------------------
/// Straight distance between two points.
/// @code
/// robotik::Length const gap = robotik::distance(tool.position, cube.position);
/// @endcode
/// @param p_a First point (m).
/// @param p_b Second point (m).
/// @return |p_a - p_b|.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length distance(Vector3 const& p_a, Vector3 const& p_b)
{
    return Length(compages::vector::distance(p_a, p_b));
}

// ----------------------------------------------------------------------------
/// Straight distance between the origins of two frames; the rotations are
/// not compared.
/// @param p_a First frame.
/// @param p_b Second frame, in the same parent frame as @p p_a.
/// @return Distance between their positions.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length distance(Pose const& p_a, Pose const& p_b)
{
    return distance(p_a.position, p_b.position);
}

// ----------------------------------------------------------------------------
/// Distance seen from above: X and Y only, Z is ignored. For "is the tool
/// above the cube", or a robot on a floor.
/// @param p_a First point (m).
/// @param p_b Second point (m).
/// @return Distance between their projections on the XY plane.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length planarDistance(Vector3 const& p_a,
                                           Vector3 const& p_b)
{
    return distance(Vector3(p_a.x, p_a.y, 0.0), Vector3(p_b.x, p_b.y, 0.0));
}

} // namespace robotik

/// The unit suffixes: `0.01_m`, `0.2_rad`, `90.0_deg`, `0.5_s`. Write
/// `using namespace robotik::literals;` in a function to use them.
namespace robotik::literals
{
using namespace compages::si::literals;
} // namespace robotik::literals
