// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/PlanningDomain.hpp"

#include <cctype>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
void PlanningDomain::observe(std::string_view p_predicate, Observer p_observer)
{
    m_observers[lowerCase(p_predicate)] = std::move(p_observer);
}

// -----------------------------------------------------------------------------
void PlanningDomain::derive(std::string_view p_predicate,
                            Derivation p_derivation)
{
    m_derivations[lowerCase(p_predicate)] = std::move(p_derivation);
}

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
void PlanningDomain::offer(std::string p_predicate)
{
    std::string name = lowerCase(p_predicate);
    for (std::string const& offered : m_offered)
    {
        if (offered == name)
        {
            throw std::logic_error("PlanningDomain::offer: the goal '" +
                                   name + "' is already offered");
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
