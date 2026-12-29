// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Mobility/WheelLayout.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

namespace robotik
{

namespace
{
//! Below this ratio of the determinant to the product of the diagonal, the
//! normal matrix is singular: the wheels do not fix the three velocities.
constexpr double SINGULAR = 1e-9;
//! Below this turn in one step, the arc is computed as a straight line plus
//! its first correction (avoids dividing by a turn close to zero).
constexpr double STRAIGHT = 1e-9;

// -----------------------------------------------------------------------------
//! Start of an error message about one wheel. Built only on a failure, so
//! that a layout made on the way allocates nothing.
std::string nameOf(std::size_t p_index)
{
    return "wheel " + std::to_string(p_index) + ": ";
}

//! Weight given to a wheel whose weight is zero or less, so that the
//! normal matrix of a valid layout stays invertible.
constexpr double MIN_WEIGHT = 1e-6;

// -----------------------------------------------------------------------------
//! Adds p_weight × row × row^T to the normal matrix.
void addOuter(double (&p_normal)[3][3],
              std::array<double, 3> const& p_row,
              double p_weight)
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            p_normal[i][j] += p_weight * p_row[i] * p_row[j];
        }
    }
}

// -----------------------------------------------------------------------------
//! Inverse of a symmetric 3 × 3 matrix by its cofactors.
//! @return False when it is singular: the wheels cannot tell forward,
//!   sideways and turn apart.
bool invert(double const (&p_n)[3][3], double (&p_inverse)[3][3])
{
    auto const& n = p_n;
    double const c00 = n[1][1] * n[2][2] - n[1][2] * n[2][1];
    double const c01 = n[1][2] * n[2][0] - n[1][0] * n[2][2];
    double const c02 = n[1][0] * n[2][1] - n[1][1] * n[2][0];
    double const det = n[0][0] * c00 + n[0][1] * c01 + n[0][2] * c02;
    double const diagonal = n[0][0] * n[1][1] * n[2][2];
    if (!(diagonal > 0.0) || det <= SINGULAR * diagonal)
    {
        return false;
    }
    p_inverse[0][0] = c00 / det;
    p_inverse[0][1] = (n[0][2] * n[2][1] - n[0][1] * n[2][2]) / det;
    p_inverse[0][2] = (n[0][1] * n[1][2] - n[0][2] * n[1][1]) / det;
    p_inverse[1][0] = c01 / det;
    p_inverse[1][1] = (n[0][0] * n[2][2] - n[0][2] * n[2][0]) / det;
    p_inverse[1][2] = (n[0][2] * n[1][0] - n[0][0] * n[1][2]) / det;
    p_inverse[2][0] = c02 / det;
    p_inverse[2][1] = (n[0][1] * n[2][0] - n[0][0] * n[2][1]) / det;
    p_inverse[2][2] = (n[0][0] * n[1][1] - n[0][1] * n[1][0]) / det;
    return true;
}
} // namespace

// -----------------------------------------------------------------------------
Result<WheelLayout> WheelLayout::create(std::span<Wheel const> p_wheels)
{
    if (p_wheels.empty())
    {
        return failure("a wheel layout needs at least one wheel");
    }
    if (p_wheels.size() > MAX_WHEELS)
    {
        return failure("a wheel layout has at most " +
                       std::to_string(MAX_WHEELS) + " wheels, not " +
                       std::to_string(p_wheels.size()));
    }

    WheelLayout layout;
    layout.m_count = p_wheels.size();
    // Normal matrix of the least squares problem: sum of row × row^T over
    // the wheel equations and the "no side slip" equations of fixed wheels.
    double normal[3][3] = {};
    for (std::size_t w = 0; w < p_wheels.size(); ++w)
    {
        Wheel const& wheel = p_wheels[w];
        double const x = wheel.x.value();
        double const y = wheel.y.value();
        double const a = wheel.forward;
        double const b = wheel.lateral;
        double const r = wheel.radius.value();
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(a) ||
            !std::isfinite(b))
        {
            return failure(nameOf(w) +
                           "the position and shares must be finite");
        }
        if (!std::isfinite(r) || r <= 0.0)
        {
            return failure(nameOf(w) + "the radius must be above zero");
        }
        if (a == 0.0 && b == 0.0)
        {
            return failure(nameOf(w) + "forward and lateral are both zero: "
                                       "the wheel pushes nowhere");
        }
        // The contact point moves at (vx - yaw y, vy + yaw x).
        layout.m_wheels[w] = wheel;
        layout.m_rows[w] = { a, b, b * x - a * y };
        addOuter(normal, layout.m_rows[w], 1.0);
        if (wheel.kind == Wheel::Kind::Fixed)
        {
            // Speed across the rolling direction (-b, a): zero.
            layout.m_sides[w] = { -b, a, a * x + b * y };
            addOuter(normal, layout.m_sides[w], 1.0);
        }
    }

    double inverse[3][3];
    if (!invert(normal, inverse))
    {
        return failure("the wheels do not give the velocity of the base: "
                       "they cannot tell all of forward, sideways and turn "
                       "apart (on one line, or too few)");
    }

    // The side equations ask for zero: only the wheel columns of the
    // solution matter. velocity = inverse × row(w) × rim speed(w).
    for (std::size_t w = 0; w < layout.m_count; ++w)
    {
        auto const& row = layout.m_rows[w];
        for (int i = 0; i < 3; ++i)
        {
            layout.m_solve[i][w] = inverse[i][0] * row[0] +
                                   inverse[i][1] * row[1] +
                                   inverse[i][2] * row[2];
        }
    }
    return layout;
}

// -----------------------------------------------------------------------------
Result<WheelLayout>
WheelLayout::differential(Length p_radius, Length p_track, Length p_axle)
{
    if (!(p_track.value() > 0.0))
    {
        return failure("the track of a differential drive must be above zero");
    }
    Length const half = p_track / 2.0;
    Wheel const wheels[2] = {
        { p_axle, half, 1.0, 0.0, p_radius, Wheel::Kind::Fixed },
        { p_axle, -half, 1.0, 0.0, p_radius, Wheel::Kind::Fixed }
    };
    return create(wheels);
}

// -----------------------------------------------------------------------------
Result<WheelLayout>
WheelLayout::mecanum(Length p_radius, Length p_half_length, Length p_half_track)
{
    // X layout: a front left wheel pushes forward and to the right.
    Length const l = p_half_length;
    Length const w = p_half_track;
    Wheel const wheels[4] = {
        { l, w, 1.0, -1.0, p_radius, Wheel::Kind::Omni },
        { l, -w, 1.0, 1.0, p_radius, Wheel::Kind::Omni },
        { -l, w, 1.0, 1.0, p_radius, Wheel::Kind::Omni },
        { -l, -w, 1.0, -1.0, p_radius, Wheel::Kind::Omni }
    };
    return create(wheels);
}

// -----------------------------------------------------------------------------
Result<WheelLayout> WheelLayout::kiwi(Length p_radius, Length p_distance)
{
    Wheel wheels[3];
    for (int i = 0; i < 3; ++i)
    {
        // Rolls along the anticlockwise tangent of the circle.
        double const angle = 2.0 * std::numbers::pi * i / 3.0;
        wheels[i] = { p_distance * std::cos(angle),
                      p_distance * std::sin(angle),
                      -std::sin(angle),
                      std::cos(angle),
                      p_radius,
                      Wheel::Kind::Omni };
    }
    return create(wheels);
}

// -----------------------------------------------------------------------------
void WheelLayout::writeWheelSpeeds(
    PlanarVelocity const& p_velocity,
    std::span<AngularVelocity> p_speeds) const noexcept
{
    double const v[3] = { p_velocity.forward.value(),
                          p_velocity.lateral.value(),
                          p_velocity.yaw.value() };
    for (std::size_t w = 0; w < m_count; ++w)
    {
        auto const& row = m_rows[w];
        double const rim = row[0] * v[0] + row[1] * v[1] + row[2] * v[2];
        p_speeds[w] = AngularVelocity(rim / m_wheels[w].radius.value());
    }
}

// -----------------------------------------------------------------------------
PlanarVelocity WheelLayout::readBaseVelocity(
    std::span<AngularVelocity const> p_speeds) const noexcept
{
    double v[3] = {};
    for (std::size_t w = 0; w < m_count; ++w)
    {
        double const rim = p_speeds[w].value() * m_wheels[w].radius.value();
        for (int i = 0; i < 3; ++i)
        {
            v[i] += m_solve[i][w] * rim;
        }
    }
    return { LinearVelocity(v[0]),
             LinearVelocity(v[1]),
             AngularVelocity(v[2]) };
}

// -----------------------------------------------------------------------------
PlanarVelocity WheelLayout::readWeightedVelocity(
    std::span<AngularVelocity const> p_speeds,
    std::span<double const> p_weights) const noexcept
{
    double normal[3][3] = {};
    double rhs[3] = {};
    for (std::size_t w = 0; w < m_count; ++w)
    {
        double const weight = std::max(p_weights[w], MIN_WEIGHT);
        auto const& row = m_rows[w];
        addOuter(normal, row, weight);
        double const rim = p_speeds[w].value() * m_wheels[w].radius.value();
        for (int i = 0; i < 3; ++i)
        {
            rhs[i] += weight * row[i] * rim;
        }
        if (m_wheels[w].kind == Wheel::Kind::Fixed)
        {
            // The rule of no side slip holds for a free wheel too.
            addOuter(normal, m_sides[w], 1.0);
        }
    }
    double inverse[3][3];
    if (!invert(normal, inverse))
    {
        return readBaseVelocity(p_speeds);
    }
    double v[3];
    for (int i = 0; i < 3; ++i)
    {
        v[i] = inverse[i][0] * rhs[0] + inverse[i][1] * rhs[1] +
               inverse[i][2] * rhs[2];
    }
    return { LinearVelocity(v[0]),
             LinearVelocity(v[1]),
             AngularVelocity(v[2]) };
}

// -----------------------------------------------------------------------------
bool WheelLayout::isHolonomic() const noexcept
{
    return std::none_of(m_wheels.begin(),
                        m_wheels.begin() + static_cast<std::ptrdiff_t>(m_count),
                        [](Wheel const& p_wheel)
                        { return p_wheel.kind == Wheel::Kind::Fixed; });
}

// -----------------------------------------------------------------------------
double limitWheelSpeeds(std::span<AngularVelocity> p_speeds,
                        AngularVelocity p_limit) noexcept
{
    double peak = 0.0;
    for (AngularVelocity const speed : p_speeds)
    {
        peak = std::max(peak, std::abs(speed.value()));
    }
    double const limit = p_limit.value();
    if (!(limit > 0.0) || peak <= limit)
    {
        return 1.0;
    }
    double const scale = limit / peak;
    for (AngularVelocity& speed : p_speeds)
    {
        speed = AngularVelocity(speed.value() * scale);
    }
    return scale;
}

// -----------------------------------------------------------------------------
Pose integrate(Pose const& p_pose,
               PlanarVelocity const& p_velocity,
               Seconds p_dt) noexcept
{
    double const dt = p_dt.value();
    double const vx = p_velocity.forward.value();
    double const vy = p_velocity.lateral.value();
    double const turn = p_velocity.yaw.value() * dt;
    // Displacement in the frame of the base at the start of the step.
    double dx;
    double dy;
    if (std::abs(turn) < STRAIGHT)
    {
        dx = (vx - vy * turn / 2.0) * dt;
        dy = (vy + vx * turn / 2.0) * dt;
    }
    else
    {
        double const s = std::sin(turn) / turn;
        double const c = (1.0 - std::cos(turn)) / turn;
        dx = (vx * s - vy * c) * dt;
        dy = (vx * c + vy * s) * dt;
    }
    double const heading = yaw(p_pose.rotation).value();
    double const cos_h = std::cos(heading);
    double const sin_h = std::sin(heading);
    Pose next = p_pose;
    next.position.x += cos_h * dx - sin_h * dy;
    next.position.y += sin_h * dx + cos_h * dy;
    next.rotation = Quaternion::fromAngleAxis(
        Radians(std::remainder(heading + turn, 2.0 * std::numbers::pi)),
        { 0.0, 0.0, 1.0 });
    return next;
}

} // namespace robotik
