// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Math.hpp
//! Names the units, positions and rotations used by RobotIK.
//!
//! The quantity types come from the units library used by Compages, so a
//! robot and its picture use the same units. This header gives them short
//! names and groups the three quantities of a planar velocity command.
//!
//! A unit is part of the type: a duration cannot be added to a length, and
//! a function asking for an angle cannot be given metres by mistake.
//!
//! @code
//! robotik::Seconds const dt(0.01);
//! robotik::Pose tool;
//! tool.position = robotik::Vector3(0.3, 0.0, 0.2);
//! tool.rotation = robotik::Quaternion::fromRpy(robotik::Radians(0.0),
//!                                              robotik::Radians(1.5708),
//!                                              robotik::Radians(0.0));
//! double const heading = robotik::yaw(tool.rotation).value();
//! double const reach = robotik::norm(tool.position);
//! robotik::Length const gap = robotik::distance(tool, robotik::Pose{});
//! @endcode
//!
//! @par Contract
//! - Promises: every quantity has its unit in its type; @c Pose is a position
//!   in metres plus a unit quaternion (w, x, y, z).
//! - Expects: Z up, metres, radians (see doc/reference/glossary.md, "Frame").
// ****************************************************************************

#pragma once

#include "Compages/Core/Pose.hpp"
#include "Compages/Core/Units.hpp"

#include <cmath>
#include <type_traits>

namespace robotik
{

using compages::si::AngularAcceleration; //!< Turn acceleration (rad/s²).
using compages::si::AngularVelocity;     //!< Turn rate (rad/s).
using compages::si::Force;               //!< Force (N).
using compages::si::Length;              //!< Distance (m).
using compages::si::LinearVelocity;      //!< Speed (m/s).
using compages::si::Radians;             //!< Angle (rad).
using compages::si::Seconds;             //!< Duration (s).
using compages::si::Torque;              //!< Torque (N.m).

using Lengthf =
    ::units::unit_t<::units::length::meters, float>; //!< Float distance buffer.
using Mass = ::units::mass::kilogram_t;              //!< Mass (kg).
using Frequency = ::units::frequency::hertz_t; //!< Cycles per second (Hz).
using LinearAcceleration = ::units::acceleration::meters_per_second_squared_t;
//! How fast a linear acceleration changes (m/s³): the jerk of a sliding joint.
using LinearJerk = ::units::unit_t<::units::compound_unit<
    ::units::length::meters,
    ::units::inverse<::units::cubed<::units::time::seconds>>>>;
//! How fast an angular acceleration changes (rad/s³): the jerk of a turning
//! joint.
using AngularJerk = ::units::unit_t<::units::compound_unit<
    ::units::angle::radians,
    ::units::inverse<::units::cubed<::units::time::seconds>>>>;
using MomentOfInertia = ::units::unit_t<
    ::units::compound_unit<::units::mass::kilograms,
                           ::units::squared<::units::length::meters>>>;

// ****************************************************************************
//! Velocity command on a floor plane, expressed in the robot base frame.
//! Keeping the turn rate separate prevents treating it as a linear speed.
//! @code
//! robotik::PlanarVelocity command{ LinearVelocity(0.3), LinearVelocity(0.0),
//!                                  AngularVelocity(0.5) };
//! @endcode
// ****************************************************************************
struct PlanarVelocity
{
    LinearVelocity forward{}; //!< Speed along base X.
    LinearVelocity lateral{}; //!< Speed along base Y.
    AngularVelocity yaw{};    //!< Turn rate about base Z.
};

// ----------------------------------------------------------------------------
//! The command of a base for a velocity known in the world frame: "go north"
//! becomes "go left" for a base that looks east.
//! @param p_yaw Heading of the base in the world.
//! @param p_x Speed along world X.
//! @param p_y Speed along world Y.
//! @param p_turn Turn rate, the same in both frames.
//! @return The velocity in the base frame. It limits nothing.
// ----------------------------------------------------------------------------
[[nodiscard]] inline PlanarVelocity toBaseVelocity(Radians p_yaw,
                                                   LinearVelocity p_x,
                                                   LinearVelocity p_y,
                                                   AngularVelocity p_turn)
{
    double const c = std::cos(p_yaw.value());
    double const s = std::sin(p_yaw.value());
    return { c * p_x + s * p_y, -s * p_x + c * p_y, p_turn };
}

//! Position (m) or direction, in double precision: the type of
//! @c Pose::position. A quantity that is not a length has its own type
//! below (@ref Vector3mps, @ref Vector3N...).
using Vector3 = compages::Vector3g;
//! A move along X, Y, Z with its unit: `Vector3m(0.0_m, 0.0_m, 0.01_m)`.
using Vector3m = compages::Vector3m;
//! Three turns about X, Y, Z with their unit (rad).
using Vector3rad = compages::Vector<Radians, 3u>;
//! A velocity along X, Y, Z (m/s).
using Vector3mps = compages::Vector<LinearVelocity, 3u>;
//! A turn rate about X, Y, Z (rad/s).
using Vector3radps = compages::Vector<AngularVelocity, 3u>;
//! An acceleration along X, Y, Z (m/s²).
using Vector3mps2 = compages::Vector<LinearAcceleration, 3u>;
//! A force along X, Y, Z (N).
using Vector3N = compages::Vector<Force, 3u>;
//! A torque about X, Y, Z (N.m).
using Vector3Nm = compages::Vector<Torque, 3u>;
//! Moments of inertia about X, Y, Z (kg.m²).
using Vector3kgm2 = compages::Vector<MomentOfInertia, 3u>;

// ----------------------------------------------------------------------------
//! The numbers of a vector with a unit, in SI, for a computation inside an
//! implementation (a filter, a physics engine). Call it once at the top,
//! then give the result back with @ref withUnit.
//! @code
//! robotik::Vector3 const v = robotik::plain(track.velocity); // m/s
//! @endcode
//! @param p_vector A vector of quantities (m, m/s, N...).
//! @return The same values without their unit.
// ----------------------------------------------------------------------------
template <typename Q>
[[nodiscard]] inline Vector3 plain(compages::Vector<Q, 3u> const& p_vector)
{
    return Vector3(p_vector.x.value(), p_vector.y.value(), p_vector.z.value());
}

// ----------------------------------------------------------------------------
//! Gives SI numbers their unit back: the reverse of @ref plain.
//! @code
//! track.velocity = robotik::withUnit<robotik::LinearVelocity>(v);
//! @endcode
//! @tparam Q Unit of each value (@c Length, @c LinearVelocity, @c Force...).
//! @param p_values Values in SI.
//! @return The vector of quantities.
// ----------------------------------------------------------------------------
template <typename Q>
[[nodiscard]] inline compages::Vector<Q, 3u> withUnit(Vector3 const& p_values)
{
    return compages::Vector<Q, 3u>(Q(p_values.x), Q(p_values.y), Q(p_values.z));
}
// ----------------------------------------------------------------------------
//! Displacement in metres at constant velocity, in the same frame.
//! Convert to the plain coordinates of Pose only after multiplying by time.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Vector3 displacement(Vector3mps const& p_velocity,
                                          Seconds p_dt)
{
    return Vector3((p_velocity.x * p_dt).value(),
                   (p_velocity.y * p_dt).value(),
                   (p_velocity.z * p_dt).value());
}

//! Rotation as a unit quaternion (w, x, y, z).
using Quaternion = compages::Quatd;
//! Where a frame is and how it is turned, in its parent frame (position in m).
using Pose = compages::Posed;

using compages::yaw;          //!< Heading about Z of a rotation.
using compages::vector::norm; //!< Length of a vector.

//! True when a value of type @p From may be given where @p To is expected: two
//! quantities of the same kind, such as degrees and radians. A plain number is
//! no quantity. For a template that must refuse a wrong unit in its signature:
//! the compiler then shows the line of the caller.
template <class From, class To>
concept SameQuantity = ::units::traits::is_unit_t<From>::value &&
                       ::units::traits::is_convertible_unit_t<From, To>::value;

// ----------------------------------------------------------------------------
//! Tells whether two quantities are equal, up to an error that you accept. The
//! three have the same unit: an angle is not compared with a length.
//! @code
//! if (robotik::isNear(angle, 0.3_rad, 0.02_rad)) ...
//! @endcode
//! @return True when |p_a - p_b| <= @p p_error; false for a value that is not a
//!   number.
// ----------------------------------------------------------------------------
template <typename Q>
[[nodiscard]] inline bool
isNear(Q p_a, std::type_identity_t<Q> p_b, std::type_identity_t<Q> p_error)
{
    return std::abs((p_a - p_b).value()) <= p_error.value();
}

// ----------------------------------------------------------------------------
//! Straight distance between two points.
//! @code
//! robotik::Length const gap = robotik::distance(tool.position, cube.position);
//! @endcode
//! @param p_a First point (m).
//! @param p_b Second point (m).
//! @return |p_a - p_b|.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length distance(Vector3 const& p_a, Vector3 const& p_b)
{
    return Length(compages::vector::distance(p_a, p_b));
}

// ----------------------------------------------------------------------------
//! Tells whether two points, or two displacements, are at the same place, up to
//! an error that you accept.
//! @code
//! if (robotik::isNear(tool.position, cube.position, 0.01_m)) ...
//! @endcode
//! @return True when their distance is @p p_error at most.
// ----------------------------------------------------------------------------
[[nodiscard]] inline bool
isNear(Vector3 const& p_a, Vector3 const& p_b, Length p_error)
{
    return distance(p_a, p_b) <= p_error;
}

// ----------------------------------------------------------------------------
//! How much a frame must turn to have the orientation of another one: one angle,
//! by the shorter way, about the axis that does it in one turn.
//! @code
//! robotik::Radians const turn = robotik::angleBetween(now.rotation, goal.rotation);
//! @endcode
//! @param p_a First orientation (unit quaternion).
//! @param p_b Second orientation, in the same frame.
//! @return Between 0 and pi.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Radians angleBetween(Quaternion const& p_a,
                                          Quaternion const& p_b)
{
    // The rotation from one to the other: its vector part is the sine of the
    // half angle, its w the cosine. atan2 stays exact for a small angle.
    Vector3 const sine(
        p_a.w * p_b.x - p_a.x * p_b.w - p_a.y * p_b.z + p_a.z * p_b.y,
        p_a.w * p_b.y + p_a.x * p_b.z - p_a.y * p_b.w - p_a.z * p_b.x,
        p_a.w * p_b.z - p_a.x * p_b.y + p_a.y * p_b.x - p_a.z * p_b.w);
    double const cosine =
        p_a.w * p_b.w + p_a.x * p_b.x + p_a.y * p_b.y + p_a.z * p_b.z;
    return Radians(2.0 * std::atan2(norm(sine), std::abs(cosine)));
}

// ----------------------------------------------------------------------------
//! Straight distance between the origins of two frames; the rotations are
//! not compared.
//! @param p_a First frame.
//! @param p_b Second frame, in the same parent frame as @p p_a.
//! @return Distance between their positions.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length distance(Pose const& p_a, Pose const& p_b)
{
    return distance(p_a.position, p_b.position);
}

// ----------------------------------------------------------------------------
//! Distance seen from above: X and Y only, Z is ignored. For "is the tool
//! above the cube", or a robot on a floor.
//! @param p_a First point (m).
//! @param p_b Second point (m).
//! @return Distance between their projections on the XY plane.
// ----------------------------------------------------------------------------
[[nodiscard]] inline Length planarDistance(Vector3 const& p_a,
                                           Vector3 const& p_b)
{
    return distance(Vector3(p_a.x, p_a.y, 0.0), Vector3(p_b.x, p_b.y, 0.0));
}

} // namespace robotik

//! The unit suffixes: `0.01_m`, `0.2_rad`, `90.0_deg`, `0.5_s`. Write
//! `using namespace robotik::literals;` in a function to use them.
namespace robotik::literals
{
using namespace compages::si::literals;
} // namespace robotik::literals
