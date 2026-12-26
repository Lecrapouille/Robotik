// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PolicyContract.hpp
//! Reads the settings a learned policy was trained with (gains, scales, one
//! number per joint) from its file, and refuses a list of another size.
//!
//! @par Contract
//! - Errors: a wrong value or size is a @c std::runtime_error with its key.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Assets/Config.hpp"

#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace policy_support
{

//! Reads a policy contract array and reports a wrong shape or value.
inline std::vector<double> numbers(robotik::ConfigNode const& p_node,
                                   std::string_view p_key,
                                   std::size_t p_size)
{
    std::vector<double> values;
    for (robotik::ConfigNode const& item : p_node.at(p_key).items())
    {
        std::optional<double> const value = item.asNumber();
        if (!value)
        {
            throw std::runtime_error("walk." + std::string(p_key) +
                                     ": not a number");
        }
        values.push_back(*value);
    }
    if (values.size() != p_size)
    {
        throw std::runtime_error("walk." + std::string(p_key) + ": " +
                                 std::to_string(values.size()) +
                                 " values for " + std::to_string(p_size) +
                                 " joints");
    }
    return values;
}

} // namespace policy_support
