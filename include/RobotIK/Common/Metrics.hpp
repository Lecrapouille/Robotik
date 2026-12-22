// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Metrics.hpp
//! Keeps the named measurements of a run, such as its time or number of laps.
//!
//! A scenario logic publishes what it measures (@c laps, @c cross_track.max...),
//! the cell adds @c time and @c controller.success. The conditions of a
//! scenario read them by name (Condition.hpp), without the library knowing
//! what they mean:
//! @code
//! controller.success
//! (< time 60)
//! (< cross_track.max 0.08)
//! @endcode
//!
//! @par Contract
//! - Promises: an unknown metric is reported as such, never read as 0.
//! - Expects: metric names are free text without spaces or parentheses.
// ****************************************************************************

#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Flat table of named values (insertion order kept).
//!
//! A scenario logic publishes numbers here (@c laps, @c reach.error); conditions,
//! reports and RL rewards read them by name. Numbers only, no verdict: the
//! assertions of the scenario decide what is good. The table is filled again
//! at each measure, so a value not set this time is "not published", which
//! a condition reports as unknown rather than 0.
//!
//! Why this storage: a step clears the table and sets the same names in the
//! same order. @ref clear keeps the strings, and @ref set first looks at the
//! slot the name had last time: one compare, no allocation, when the order
//! does not change. A new name or a new order falls back to a linear search,
//! which is faster than a hash for the few tens of short names of a run.
//!
//! @code
//! robotik::Metrics metrics;
//! metrics.set("laps", 3.0);
//! metrics.set("laps", 4.0);                 // overwrites
//! double laps = metrics.get("laps").value(); // 4
//! @endcode
// ****************************************************************************
class Metrics
{
public:

    // ------------------------------------------------------------------------
    //! Creates or overwrites a value.
    //! @param p_name Metric name; dots group names (@c cross_track.max).
    //! @param p_value Measured value.
    // ------------------------------------------------------------------------
    void set(std::string_view p_name, double p_value);

    // ------------------------------------------------------------------------
    //! Reads a value.
    //! @param p_name Metric name.
    //! @return The value, or nothing when it was never set.
    // ------------------------------------------------------------------------
    [[nodiscard]] std::optional<double> get(std::string_view p_name) const;

    // ------------------------------------------------------------------------
    //! Removes every value.
    //! The strings stay allocated for the next fill.
    // ------------------------------------------------------------------------
    void clear()
    {
        m_count = 0U;
    }

    // ------------------------------------------------------------------------
    //! @return The names, in insertion order, aligned with @ref values.
    // ------------------------------------------------------------------------
    [[nodiscard]] std::span<std::string const> names() const
    {
        return { m_names.data(), m_count };
    }

    // ------------------------------------------------------------------------
    //! @return The values, aligned with @ref names.
    // ------------------------------------------------------------------------
    [[nodiscard]] std::span<double const> values() const
    {
        return { m_values.data(), m_count };
    }

private:

    //! Metric names: the first @ref m_count are set, the others are kept from
    //! an earlier fill. No name appears twice in the whole vector.
    std::vector<std::string> m_names;
    //! Values, aligned with @ref m_names.
    std::vector<double> m_values;
    //! Number of values set since the last @ref clear.
    std::size_t m_count = 0U;
};

} // namespace robotik
