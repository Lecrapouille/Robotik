// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"
#include "runtime/Common/SExpression.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
Derivation const*
PlanningDomain::findDerivation(std::string_view p_predicate) const
{
    auto const found = m_derivations.find(p_predicate);
    return found == m_derivations.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
void PlanningDomain::bind(
    std::string_view p_action,
    std::vector<std::string> p_nodes,
    std::vector<std::pair<std::string, std::string>> p_parameters)
{
    m_bindings[lowerCase(p_action)] = { std::move(p_nodes),
                                        std::move(p_parameters) };
}

// -----------------------------------------------------------------------------
//! "Grasp(?t)" becomes "Grasp({0})", as in a binding.
static std::string numbered(std::string const& p_node,
                            std::vector<Parameter> const& p_parameters)
{
    static constexpr std::string_view LETTERS =
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
    std::string result;
    std::size_t begin = 0U;
    for (std::size_t at = p_node.find('?'); at != std::string::npos;
         at = p_node.find('?', begin))
    {
        std::size_t const end =
            std::min(p_node.find_first_not_of(LETTERS, at + 1U), p_node.size());
        std::string const name =
            lowerCase(std::string_view(p_node).substr(at + 1U, end - at - 1U));
        auto const found =
            std::ranges::find(p_parameters, name, &Parameter::name);
        if (found == p_parameters.end())
        {
            throw std::invalid_argument("'" + p_node + "': ?" + name +
                                        " is not a parameter");
        }
        result += p_node.substr(begin, at - begin) + "{" +
                  std::to_string(found - p_parameters.begin()) + "}";
        begin = end;
    }
    return result + p_node.substr(begin);
}

// -----------------------------------------------------------------------------
//! One section of an action; each formula is read alone, so that a missing
//! parenthesis is found where it is.
static std::string section(std::string_view p_key,
                           std::vector<std::string> const& p_formulas)
{
    for (std::string const& text : p_formulas)
    {
        Result<SExpression> const read = parseSExpression(text);
        if (!read || read.value().kind != SExpression::Kind::List)
        {
            throw std::invalid_argument(
                "'" + text +
                "': " + (read ? "write (name ...)" : read.error()));
        }
    }
    return p_formulas.empty() ? ""
                              : "\n    " + std::string(p_key) + " (and " +
                                    joined(p_formulas, " ") + ")";
}

// -----------------------------------------------------------------------------
void PlanningDomain::action(ActionSpec const& p_action)
{
    std::string const name = lowerCase(p_action.name);
    try
    {
        if (!isPddlName(name) || m_actions.contains(name))
        {
            throw std::invalid_argument(
                m_actions.contains(name) ? "added twice" : "not a PDDL name");
        }
        if (p_action.effect.empty())
        {
            throw std::invalid_argument("no effect: no plan would use it");
        }
        std::string const text =
            "(:action " + name + "\n    :parameters (" + p_action.parameters +
            ")" + section(":precondition", p_action.precondition) +
            section(":effect", p_action.effect) + ")";
        DomainSchema const schema = robotik::require(
            parseDomain("(define (domain " + name + ") " + text + ")"));
        std::vector<Parameter> const& parameters =
            schema.actions.at(name).parameters;
        if (!p_action.run.empty())
        {
            std::vector<std::string> nodes;
            for (std::string const& node : p_action.run)
            {
                nodes.push_back(numbered(node, parameters));
            }
            bind(name, std::move(nodes));
        }
        m_actions.emplace(name, text);
    }
    catch (std::exception const& error)
    {
        throw std::invalid_argument("action '" + p_action.name +
                                    "': " + error.what());
    }
}

// -----------------------------------------------------------------------------
void PlanningDomain::offer(std::string p_predicate)
{
    std::string name = lowerCase(p_predicate);
    for (std::string const& offered : m_offered)
    {
        if (offered == name)
        {
            throw std::logic_error("PlanningDomain::offer: the goal '" + name +
                                   "' is already offered");
        }
    }
    m_offered.push_back(std::move(name));
}

// -----------------------------------------------------------------------------
void PlanningDomain::ask(std::string p_predicate,
                         std::string p_question,
                         AskRule::Revise p_revise)
{
    std::string name = lowerCase(p_predicate);
    for (AskRule const& rule : m_asked)
    {
        if (rule.predicate == name)
        {
            throw std::logic_error("PlanningDomain::ask: '" + name +
                                   "' is already asked");
        }
    }
    m_asked.push_back(
        { std::move(name), std::move(p_question), std::move(p_revise) });
}

// -----------------------------------------------------------------------------
void PlanningDomain::look(std::string_view p_predicate, std::string p_goal)
{
    std::string name = lowerCase(p_predicate);
    if (std::ranges::find(m_looks, name, &LookRule::predicate) != m_looks.end())
    {
        throw std::logic_error("PlanningDomain::look: '" + name +
                               "' has a goal already");
    }
    m_looks.push_back({ std::move(name), std::move(p_goal) });
}

// -----------------------------------------------------------------------------
void PlanningDomain::estimate(std::string_view p_predicate, Estimate p_estimate)
{
    m_estimates[lowerCase(p_predicate)] = std::move(p_estimate);
}

// -----------------------------------------------------------------------------
Estimate const* PlanningDomain::findEstimate(std::string_view p_predicate) const
{
    auto const found = m_estimates.find(p_predicate);
    return found == m_estimates.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
Observer const* PlanningDomain::observer(std::string_view p_predicate) const
{
    auto const found = m_observers.find(p_predicate);
    return found == m_observers.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
ActionBinding const* PlanningDomain::binding(std::string_view p_action) const
{
    auto const found = m_bindings.find(p_action);
    return found == m_bindings.end() ? nullptr : &found->second;
}

// -----------------------------------------------------------------------------
std::string expand(std::string_view p_pattern,
                   std::span<std::string const> p_args)
{
    std::string result;
    for (std::size_t i = 0U; i < p_pattern.size(); ++i)
    {
        std::size_t const close = p_pattern.find('}', i);
        if (p_pattern[i] == '{' && close != std::string_view::npos &&
            close > i + 1U)
        {
            std::string_view const index =
                p_pattern.substr(i + 1U, close - i - 1U);
            bool digits = true;
            for (char const c : index)
            {
                digits =
                    digits && std::isdigit(static_cast<unsigned char>(c)) != 0;
            }
            if (digits)
            {
                std::size_t const k = std::stoul(std::string(index));
                if (k >= p_args.size())
                {
                    throw std::out_of_range(
                        "'" + std::string(p_pattern) + "' uses {" +
                        std::string(index) + "} but the action has " +
                        std::to_string(p_args.size()) + " argument(s)");
                }
                result += p_args[k];
                i = close;
                continue;
            }
        }
        result += p_pattern[i];
    }
    return result;
}

} // namespace robotik
