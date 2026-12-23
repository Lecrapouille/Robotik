// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file ConstantVelocity.hpp
//! Smooths a measured position and estimates its speed, along one axis, with
//! a Kalman filter: the bricks of a tracker of people or objects.
//!
//! A detector gives a noisy position in each image. The filter keeps a
//! position, a speed and how sure it is of both (their covariance). Between
//! two images it moves the position with the speed and grows the doubt
//! (@ref robotik::predict). When a measure comes, it moves the estimate
//! towards it, by an amount that depends on the doubt of each side
//! (@ref robotik::correct). Before it corrects, a tracker asks if the
//! measure fits the doubt (@ref robotik::mahalanobis), so one wrong
//! detection does not move the estimate. A tracker in two or three
//! dimensions keeps one axis per coordinate. See the glossary: doc/reference/glossary.md
//! (Kalman filter).
//!
//! @par Contract
//! - Promises: the functions allocate nothing, take no lock and throw
//!   nothing: they may run at every control period. An axis is a plain
//!   value: copy it freely.
//! - Expects: a step of time and variances in the units of the quantity
//!   tracked (m and (m/s)² for a position in metres).
//! - Errors: an invalid input (a step of time that is not positive, a
//!   negative or infinite noise, a measure that is not finite) leaves the
//!   axis unchanged and the function returns @c false. An axis never
//!   receives a NaN from these functions.
//! - Limits: one axis alone. The axes of a tracker are independent: no
//!   correlation between x and y, no orientation.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"

namespace robotik
{

// ****************************************************************************
//! The state of one axis of a constant velocity Kalman filter: a position,
//! a speed and their covariance.
//!
//! Why: the people tracker, the object tracker and the estimators of a
//! robot (odometry, IMU) need the same filter. Written once, it is tested
//! once, and a tracker only chooses its noises.
//!
//! How: the state is x = [position, velocity]. Between two measures the
//! speed changes by a white noise of acceleration of density @c q:
//! @code{.unparsed}
//! F(dt) = [1 dt; 0 1]
//! Q(dt) = q [dt³/3 dt²/2; dt²/2 dt]
//! P    <- F P Fᵀ + Q
//! @endcode
//! A measure z of the position (H = [1 0]) with a variance r gives the gain
//! K = P Hᵀ / (H P Hᵀ + r) and P <- (I - K H) P.
//!
//! Guarantees: the covariance stays symmetric (three numbers are stored)
//! and positive when it starts positive and the noises are valid.
//!
//! Limits: the measure is a position only. The covariance update uses the
//! short form (I - K H) P, not the Joseph form: with three stored numbers
//! the matrix cannot lose its symmetry, and the short form keeps the
//! diagonal positive for the optimal gain.
//!
//! Why this choice: a filter per axis has no matrix library and no heap.
//! A filter with correlated axes (a pose with its rotation, several
//! sensors) needs another type of fixed size, when a client needs it.
//!
//! @code
//! using namespace robotik::literals;
//! robotik::ConstantVelocityAxis x =
//!     robotik::makeConstantVelocityAxis(2.0, 0.01, 4.0);
//! robotik::predict(x, 0.1_s, 1.0);      // 0.1 s later, q = 1 (m/s²)²/s
//! robotik::correct(x, 2.05, 0.01);      // measured 2.05 m, sigma 0.1 m
//! double const speed = x.velocity;
//! @endcode
// ****************************************************************************
struct ConstantVelocityAxis
{
    //! Estimated position, in the unit of the quantity tracked.
    double position = 0.0;
    //! Estimated speed, in that unit per second.
    double velocity = 0.0;
    //! Variance of the position.
    double position_variance = 1.0;
    //! Covariance of the position and the speed.
    double covariance = 0.0;
    //! Variance of the speed.
    double velocity_variance = 1.0;
};

// -----------------------------------------------------------------------------
//! @return An axis at rest at @p p_position, with a doubt of
//! @p p_position_variance on the position and @p p_velocity_variance on the
//! speed (no covariance between the two).
// -----------------------------------------------------------------------------
[[nodiscard]] inline ConstantVelocityAxis
makeConstantVelocityAxis(double p_position,
                         double p_position_variance,
                         double p_velocity_variance) noexcept
{
    ConstantVelocityAxis axis;
    axis.position = p_position;
    axis.position_variance = p_position_variance;
    axis.velocity_variance = p_velocity_variance;
    return axis;
}

// -----------------------------------------------------------------------------
//! Moves the axis @p p_dt later with its speed and grows its doubt.
//! @param p_axis The axis to move.
//! @param p_dt Time since the state of the axis; must be positive.
//! @param p_acceleration_noise Density @c q of the white noise of
//! acceleration ((unit/s²)² per second, the square of the random walk of
//! the speed): how fast the tracked thing may change its speed.
//! @return @c false, and the axis unchanged, for an invalid input.
// -----------------------------------------------------------------------------
bool predict(ConstantVelocityAxis& p_axis,
             Seconds p_dt,
             double p_acceleration_noise) noexcept;

// -----------------------------------------------------------------------------
//! Corrects the axis with a measured position.
//! @param p_axis The axis to correct, already predicted to the time of the
//! measure.
//! @param p_measure The measured position.
//! @param p_measure_variance Variance of the measure; must be positive.
//! @return @c false, and the axis unchanged, for an invalid input.
// -----------------------------------------------------------------------------
bool correct(ConstantVelocityAxis& p_axis,
             double p_measure,
             double p_measure_variance) noexcept;

// -----------------------------------------------------------------------------
//! Says how far a measure is from the estimate, in units of the doubt of
//! both: the squared innovation divided by its variance,
//! (z - x)² / (P + r). Sum it over the axes of a tracker and compare it to
//! @ref CHI2_95_2D or @ref CHI2_95_3D: a measure above the limit has less
//! than 5 % chance to come from the tracked thing.
//! @param p_axis The axis, already predicted to the time of the measure.
//! @param p_measure The measured position.
//! @param p_measure_variance Variance of the measure; must be positive.
//! @return The squared distance, without unit; infinity for an invalid
//! input, so a wrong measure never passes a gate.
// -----------------------------------------------------------------------------
[[nodiscard]] double mahalanobis(ConstantVelocityAxis const& p_axis,
                                 double p_measure,
                                 double p_measure_variance) noexcept;

//! Limit of the squared Mahalanobis distance over two independent axes
//! that keeps 95 % of the true measures (chi-squared, 2 degrees of freedom).
inline constexpr double CHI2_95_2D = 5.991;
//! Same limit over three axes (chi-squared, 3 degrees of freedom).
inline constexpr double CHI2_95_3D = 7.815;

} // namespace robotik
