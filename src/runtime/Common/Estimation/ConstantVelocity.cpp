// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Estimation/ConstantVelocity.hpp"

#include <cmath>
#include <limits>

namespace robotik
{

// -----------------------------------------------------------------------------
bool predict(ConstantVelocityAxis& p_axis,
             Seconds p_dt,
             double p_acceleration_noise) noexcept
{
    double const dt = p_dt.value();
    if (!(dt > 0.0) || !std::isfinite(dt) || !(p_acceleration_noise >= 0.0) ||
        !std::isfinite(p_acceleration_noise))
    {
        return false;
    }
    double const q = p_acceleration_noise;
    p_axis.position += p_axis.velocity * dt;
    p_axis.position_variance += 2.0 * dt * p_axis.covariance +
                                dt * dt * p_axis.velocity_variance +
                                q * dt * dt * dt / 3.0;
    p_axis.covariance += dt * p_axis.velocity_variance + q * dt * dt / 2.0;
    p_axis.velocity_variance += q * dt;
    return true;
}

// -----------------------------------------------------------------------------
bool correct(ConstantVelocityAxis& p_axis,
             double p_measure,
             double p_measure_variance) noexcept
{
    if (!std::isfinite(p_measure) || !(p_measure_variance > 0.0) ||
        !std::isfinite(p_measure_variance))
    {
        return false;
    }
    double const s = p_axis.position_variance + p_measure_variance;
    double const kp = p_axis.position_variance / s;
    double const kv = p_axis.covariance / s;
    double const innovation = p_measure - p_axis.position;
    p_axis.position += kp * innovation;
    p_axis.velocity += kv * innovation;
    p_axis.velocity_variance -= kv * p_axis.covariance;
    p_axis.covariance *= (1.0 - kp);
    p_axis.position_variance *= (1.0 - kp);
    return true;
}

// -----------------------------------------------------------------------------
double mahalanobis(ConstantVelocityAxis const& p_axis,
                   double p_measure,
                   double p_measure_variance) noexcept
{
    double const s = p_axis.position_variance + p_measure_variance;
    double const innovation = p_measure - p_axis.position;
    if (!std::isfinite(innovation) || !(p_measure_variance > 0.0) ||
        !std::isfinite(s) || !(s > 0.0))
    {
        return std::numeric_limits<double>::infinity();
    }
    return innovation * innovation / s;
}

} // namespace robotik
