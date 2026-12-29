// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Resolution.hpp"

#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
Resolution
resolve(Goal p_goal, Knowledge const& p_knowledge, CellContext const& p_context)
{
    using Outcome = Resolution::Outcome;
    Resolution result{ .goal = std::move(p_goal) };
    Goal& goal = result.goal;
    auto const unknown = [&]
    {
        result.outcome = Outcome::Unknown;
        result.missing =
            p_knowledge.findUnknown(getDescription(goal), p_context);
    };
    while ((result.variable = findSubject(goal)))
    {
        std::vector<std::string> fit;
        std::vector<std::string> may_fit;
        for (Match const& match :
             p_knowledge.findDescribed(goal, *result.variable, p_context))
        {
            (match.value == Truth::True ? fit : may_fit)
                .push_back(match.objects.at(result.variable->name));
        }
        if (fit.size() == 1U)
        {
            // The description is read again for the next one, with this object.
            goal = choose(std::move(goal), result.variable->name, fit.front());
            continue;
        }
        if (!fit.empty())
        {
            result.outcome = Outcome::Several;
            result.objects = std::move(fit);
            return result;
        }
        if (may_fit.empty())
        {
            result.outcome = Outcome::None;
            return result;
        }
        result.objects = std::move(may_fit);
        unknown();
        return result;
    }
    if (goal.now.empty())
    {
        return result;
    }
    // Nothing to choose: a condition to start.
    switch (p_knowledge.evaluate(getDescription(goal), p_context))
    {
        case Truth::True:
            goal = endDescription(std::move(goal));
            break;
        case Truth::False:
            result.outcome = Outcome::None;
            break;
        case Truth::Unknown:
            unknown();
            break;
    }
    return result;
}

} // namespace robotik
