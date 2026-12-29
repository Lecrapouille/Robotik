// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Estimation/Existence.hpp"

#include <algorithm>
#include <cmath>

namespace robotik
{

// -----------------------------------------------------------------------------
bool weigh(Existence& p_existence,
           double p_evidence,
           Seconds p_stamp,
           ExistenceRule const& p_rule) noexcept
{
    double const tau = p_rule.time_constant.value();
    double const stamp = p_stamp.value();
    bool const first = p_existence.stamp.value() < 0.0;
    if (!(p_evidence >= 0.0) || !(p_evidence <= 1.0) || !std::isfinite(stamp) ||
        !(tau > 0.0) || !std::isfinite(tau) ||
        !(p_rule.longest_gap.value() > 0.0) || !(p_rule.leave >= 0.0) ||
        !(p_rule.leave < p_rule.enter) || !(p_rule.enter <= 1.0) ||
        (!first && stamp < p_existence.stamp.value()))
    {
        return false;
    }
    double const dt = first ? tau
                            : std::min(stamp - p_existence.stamp.value(),
                                       p_rule.longest_gap.value());
    double const alpha = 1.0 - std::exp(-dt / tau);
    p_existence.confidence += alpha * (p_evidence - p_existence.confidence);
    p_existence.stamp = p_stamp;
    if (p_evidence > p_rule.leave)
    {
        ++p_existence.hits;
    }
    if (p_existence.confidence <= p_rule.leave)
    {
        p_existence.confirmed = false;
        p_existence.hits = 0U;
    }
    else if (p_existence.confidence >= p_rule.enter &&
             p_existence.hits >= p_rule.hits)
    {
        p_existence.confirmed = true;
    }
    return true;
}

} // namespace robotik
