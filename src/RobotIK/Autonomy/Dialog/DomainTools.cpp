// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"

#include <algorithm>

namespace robotik
{

// -----------------------------------------------------------------------------
ObjectsByType
objectsByType(DomainSchema const& p_domain,
              std::span<std::pair<std::string, std::string> const> p_entities)
{
    ObjectsByType objects;
    for (auto const& [id, kind] : p_entities)
    {
        if (kind.empty())
        {
            continue;
        }
        // The kind, then each parent up to the root; a guard against a loop.
        std::string type = lowerCase(kind);
        for (std::size_t depth = 0U; depth < 32U && !type.empty(); ++depth)
        {
            std::vector<std::string>& ids = objects[type];
            if (std::find(ids.begin(), ids.end(), id) == ids.end())
            {
                ids.push_back(id);
            }
            auto const parent = p_domain.types.find(type);
            if (parent == p_domain.types.end() || parent->second == type)
            {
                if (type != "object")
                {
                    type = "object";
                    continue;
                }
                break;
            }
            type = parent->second;
        }
    }
    return objects;
}

// -----------------------------------------------------------------------------
Result<void>
bindGoals(DialogTools& p_tools,
          DomainSchema const& p_domain,
          std::span<std::string const> p_predicates)
{
    for (std::string const& name : p_predicates)
    {
        auto const found = p_domain.predicates.find(lowerCase(name));
        if (found == p_domain.predicates.end())
        {
            return failure("offered goal (PlanningDomain::offer): the domain '" +
                           p_domain.name + "' has no predicate '" + name + "'");
        }
        PredicateSchema const& predicate = found->second;
        if (predicate.derived)
        {
            return failure("offered goal (PlanningDomain::offer): '" + name +
                           "' is derived; offer the predicates it is made of");
        }
        std::vector<ParamSpec> params;
        for (std::size_t i = 0U; i < predicate.types.size(); ++i)
        {
            std::string const& type = predicate.types[i];
            std::size_t const same = static_cast<std::size_t>(
                std::count(predicate.types.begin(), predicate.types.end(), type));
            std::string param_name = type;
            if (same > 1U)
            {
                std::size_t rank = static_cast<std::size_t>(std::count(
                    predicate.types.begin(),
                    predicate.types.begin() + static_cast<std::ptrdiff_t>(i),
                    type));
                param_name += std::to_string(rank + 1U);
            }
            params.push_back(ParamSpec{ .name = param_name,
                                        .description = "A " + type,
                                        .kind = type });
        }
        std::string description =
            "Make (" + predicate.name + (predicate.types.empty() ? "" : " ...") +
            ") true";
        if (!predicate.comment.empty())
        {
            description += ": " + predicate.comment;
        }
        p_tools.bindGoal(std::string(GOAL_TOOL_PREFIX) + predicate.name,
                         description + ".",
                         predicate.name,
                         std::move(params));
    }
    return success();
}

} // namespace robotik
