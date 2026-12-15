// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/DomainTools.hpp"

#include <algorithm>
#include <cctype>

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
//! @return The position of the end of the list opened at @p p_open, or npos.
static std::size_t closing(std::string_view p_text, std::size_t p_open)
{
    int depth = 0;
    for (std::size_t i = p_open; i < p_text.size(); ++i)
    {
        if (p_text[i] == ';')
        {
            std::size_t const end = p_text.find('\n', i);
            if (end == std::string_view::npos)
            {
                return std::string_view::npos;
            }
            i = end;
        }
        else if (p_text[i] == '(')
        {
            ++depth;
        }
        else if (p_text[i] == ')' && --depth == 0)
        {
            return i;
        }
    }
    return std::string_view::npos;
}

// -----------------------------------------------------------------------------
std::map<std::string, std::string, std::less<>>
predicateComments(std::string_view p_text)
{
    std::map<std::string, std::string, std::less<>> comments;
    std::string const lower = lowerCase(p_text);
    std::size_t const key = lower.find(":predicates");
    if (key == std::string::npos)
    {
        return comments;
    }
    std::size_t const open = lower.rfind('(', key);
    std::size_t const end = closing(p_text, open);
    // Whole lines: the comment of the last predicate may follow the
    // parenthesis that closes the section.
    std::size_t line_start = key;
    while (line_start <= end && line_start < p_text.size())
    {
        std::size_t line_end = p_text.find('\n', line_start);
        if (line_end == std::string_view::npos)
        {
            line_end = p_text.size();
        }
        std::string_view const line = p_text.substr(line_start, line_end - line_start);
        std::size_t const paren = line.find('(');
        std::size_t const semicolon = line.find(';');
        if (paren != std::string_view::npos && semicolon != std::string_view::npos &&
            paren < semicolon)
        {
            std::size_t name_end = paren + 1U;
            while (name_end < line.size() &&
                   std::isspace(static_cast<unsigned char>(line[name_end])) == 0 &&
                   line[name_end] != ')' && line[name_end] != '(')
            {
                ++name_end;
            }
            std::string const name =
                lowerCase(line.substr(paren + 1U, name_end - paren - 1U));
            std::string_view const comment =
                detail::trim(line.substr(semicolon + 1U));
            if (!name.empty() && name != ":predicates" && !comment.empty())
            {
                comments.emplace(name, std::string(comment));
            }
        }
        line_start = line_end + 1U;
    }
    return comments;
}

// -----------------------------------------------------------------------------
Result<void>
bindGoals(DialogTools& p_tools,
          DomainSchema const& p_domain,
          std::map<std::string, std::string, std::less<>> const& p_comments,
          std::span<std::string const> p_predicates)
{
    for (std::string const& name : p_predicates)
    {
        auto const found = p_domain.predicates.find(lowerCase(name));
        if (found == p_domain.predicates.end())
        {
            return failure("dialog goals: the domain '" + p_domain.name +
                           "' has no predicate '" + name + "'");
        }
        PredicateSchema const& predicate = found->second;
        if (predicate.derived)
        {
            return failure("dialog goals: '" + name +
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
        auto const comment = p_comments.find(predicate.name);
        std::string description =
            "Make (" + predicate.name + (predicate.types.empty() ? "" : " ...") +
            ") true";
        if (comment != p_comments.end())
        {
            description += ": " + comment->second;
        }
        p_tools.bindGoal(std::string(GOAL_TOOL_PREFIX) + predicate.name,
                         description + ".",
                         predicate.name,
                         std::move(params));
    }
    return success();
}

} // namespace robotik
