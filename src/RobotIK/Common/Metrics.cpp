// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Metrics.hpp"

#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
void Metrics::set(std::string_view p_name, double p_value)
{
    // Same name at the same place as in the last fill: the usual case.
    // Names are unique in the whole vector, so it was not set before.
    if (m_count < m_names.size() && m_names[m_count] == p_name)
    {
        m_values[m_count++] = p_value;
        return;
    }
    for (std::size_t i = 0; i < m_names.size(); ++i)
    {
        if (m_names[i] != p_name)
        {
            continue;
        }
        if (i < m_count)
        {
            m_values[i] = p_value; // set again in this fill: overwrite
            return;
        }
        // Kept from an earlier fill, further on: bring it to the next slot.
        std::swap(m_names[i], m_names[m_count]);
        m_values[m_count++] = p_value;
        return;
    }
    if (m_count < m_names.size())
    {
        // Reuse the string of a name not set in this fill (it is dropped).
        m_names[m_count].assign(p_name);
        m_values[m_count++] = p_value;
        return;
    }
    m_names.emplace_back(p_name);
    m_values.push_back(p_value);
    ++m_count;
}

// -----------------------------------------------------------------------------
std::optional<double> Metrics::get(std::string_view p_name) const
{
    for (std::size_t i = 0; i < m_count; ++i)
    {
        if (m_names[i] == p_name)
        {
            return m_values[i];
        }
    }
    return std::nullopt;
}

} // namespace robotik
