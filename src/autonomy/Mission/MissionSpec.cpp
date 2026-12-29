// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/MissionSpec.hpp"

#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
ConditionQuery inputQuery(InputValues const& p_inputs)
{
    InputValues const* inputs = &p_inputs;
    return ConditionQuery{
        "input",
        1U,
        2U,
        [inputs](
            std::vector<std::string> const& p_args) -> std::optional<double>
        {
            auto const found = inputs->find(p_args[0]);
            if (found == inputs->end())
            {
                std::string const known =
                    joined(*inputs,
                           ", ",
                           [](auto const& p_input) { return p_input.first; });
                throw std::invalid_argument(
                    "the scenario has no input '" + p_args[0] +
                    "' (known: " + (known.empty() ? "none" : known) + ")");
            }
            InputValue const& input = found->second;
            if (p_args.size() == 2U)
            {
                if (std::ranges::find(input.choices, p_args[1]) ==
                    input.choices.end())
                {
                    throw std::invalid_argument(
                        "input '" + p_args[0] + "' cannot be '" + p_args[1] +
                        "': it is no value of its one_of");
                }
                return input.text == p_args[1] ? 1.0 : 0.0;
            }
            if (!input.number)
            {
                throw std::invalid_argument("input '" + p_args[0] +
                                            "' is a text: write (input " +
                                            p_args[0] + " value)");
            }
            return *input.number;
        }
    };
}

// ----------------------------------------------------------------------------
PerceptionFidelity fidelityOf(PerceptionSpec const& p_perception,
                              std::string_view p_id)
{
    auto const found = p_perception.overrides.find(p_id);
    return found == p_perception.overrides.end() ? p_perception.fidelity
                                                 : found->second;
}

// ----------------------------------------------------------------------------
bool hasGoals(MissionSpec const& p_spec)
{
    return !p_spec.knowledge.domain.empty() &&
           p_spec.controller.behavior_tree.empty() &&
           !p_spec.controller.grafcet;
}

} // namespace robotik
