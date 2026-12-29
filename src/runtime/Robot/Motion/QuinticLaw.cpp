// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TimeLaw.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace robotik::detail
{

//! Highest speed of the quintic divided by the mean speed.
static constexpr double PEAK_VELOCITY = 1.875;
//! Highest acceleration of the quintic, times T² / distance (10 / sqrt 3).
static constexpr double PEAK_ACCELERATION = 5.773502691896258;
//! Highest jerk of the quintic, times T³ / distance (at the start).
static constexpr double PEAK_JERK = 60.0;
//! A speed or an acceleration below it counts as zero.
static constexpr double AT_REST = 1e-9;

// ****************************************************************************
//! The quintic law: every joint follows 10 t³ - 15 t⁴ + 6 t⁵ over the same
//! duration, the shortest one that keeps each peak under its limit.
// ****************************************************************************
class QuinticLaw final: public TimeLaw
{
public:

    // ------------------------------------------------------------------------
    explicit QuinticLaw(std::size_t p_joints)
        : m_start(p_joints, 0.0), m_distance(p_joints, 0.0)
    {
    }

    // ------------------------------------------------------------------------
    Result<Seconds> plan(TimeLawInput const& p_input) override
    {
        double duration = 0.0;
        for (std::size_t i = 0; i < m_start.size(); ++i)
        {
            if (std::abs(p_input.from.velocity[i]) > AT_REST ||
                std::abs(p_input.from.acceleration[i]) > AT_REST)
            {
                return failure("the quintic time law starts at rest only");
            }
            m_start[i] = p_input.from.position[i];
            m_distance[i] = p_input.goal[i] - m_start[i];
            double const d = std::abs(m_distance[i]);
            duration = std::max(
                { duration,
                  PEAK_VELOCITY * d / p_input.velocity[i],
                  std::sqrt(PEAK_ACCELERATION * d / p_input.acceleration[i]),
                  std::cbrt(PEAK_JERK * d / p_input.jerk[i]) });
        }
        if (p_input.minimum_duration)
        {
            duration = std::max(duration, p_input.minimum_duration->value());
        }
        m_duration = duration;
        return Seconds(duration);
    }

    // ------------------------------------------------------------------------
    void at(Seconds p_time, MotionState& p_state) const override
    {
        double s = 1.0;
        double ds = 0.0;
        double dds = 0.0;
        if (m_duration > 0.0)
        {
            double const t = std::clamp(p_time.value() / m_duration, 0.0, 1.0);
            double const t2 = t * t;
            s = t2 * t * (10.0 - 15.0 * t + 6.0 * t2);
            ds = 30.0 * t2 * (1.0 - 2.0 * t + t2) / m_duration;
            dds = 60.0 * t * (1.0 - 3.0 * t + 2.0 * t2) /
                  (m_duration * m_duration);
        }
        for (std::size_t i = 0; i < m_start.size(); ++i)
        {
            p_state.position[i] = m_start[i] + m_distance[i] * s;
            p_state.velocity[i] = m_distance[i] * ds;
            p_state.acceleration[i] = m_distance[i] * dds;
        }
    }

private:

    //! Start positions.
    std::vector<double> m_start;
    //! Goal minus start.
    std::vector<double> m_distance;
    //! Duration of the move (s).
    double m_duration = 0.0;
};

// ----------------------------------------------------------------------------
std::unique_ptr<TimeLaw> makeQuinticLaw(std::size_t p_joints)
{
    return std::make_unique<QuinticLaw>(p_joints);
}

} // namespace robotik::detail
