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
std::vector<ParamSpec> paramsOf(PredicateSchema const& p_predicate)
{
    std::vector<std::string> const& types = p_predicate.types;
    std::vector<ParamSpec> params;
    for (std::size_t i = 0U; i < types.size(); ++i)
    {
        std::string name = types[i];
        if (std::count(types.begin(), types.end(), types[i]) > 1)
        {
            auto const rank =
                std::count(types.begin(),
                           types.begin() + static_cast<std::ptrdiff_t>(i),
                           types[i]);
            name += std::to_string(rank + 1);
        }
        params.push_back(ParamSpec{ .name = std::move(name),
                                    .description = "A " + types[i],
                                    .kind = types[i] });
    }
    return params;
}

// -----------------------------------------------------------------------------
Result<void> bindFacts(DialogTools& p_tools,
                       DomainSchema const& p_domain,
                       std::span<AskRule const> p_rules)
{
    for (AskRule const& rule : p_rules)
    {
        std::string const where = "fact a person may tell "
                                  "(PlanningDomain::ask): ";
        auto const found = p_domain.predicates.find(rule.predicate);
        if (found == p_domain.predicates.end())
        {
            return failure(where + "the domain '" + p_domain.name +
                           "' has no predicate '" + rule.predicate + "'");
        }
        PredicateSchema const& predicate = found->second;
        if (predicate.derived || predicate.types.empty())
        {
            return failure(where + "'" + rule.predicate + "' is " +
                           (predicate.derived ? "derived"
                                              : "without argument"));
        }
        std::string description =
            "The person tells the robot that (" + predicate.name + " ...)";
        if (!predicate.comment.empty())
        {
            description += ": " + predicate.comment;
        }
        p_tools.bindFact(std::string(FACT_TOOL_PREFIX) + predicate.name,
                         description + ".",
                         predicate.name,
                         paramsOf(predicate));
    }
    return success();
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
                         paramsOf(predicate));
    }
    return success();
}

} // namespace robotik
