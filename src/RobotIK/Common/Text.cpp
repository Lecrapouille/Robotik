// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Text.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Number of single-letter edits from @p_a to @p_b (Levenshtein distance).
static std::size_t editDistance(std::string_view p_a, std::string_view p_b)
{
    std::vector<std::size_t> row(p_b.size() + 1U);
    for (std::size_t j = 0; j < row.size(); ++j)
    {
        row[j] = j;
    }
    for (std::size_t i = 1; i <= p_a.size(); ++i)
    {
        std::size_t diagonal = row[0];
        row[0] = i;
        for (std::size_t j = 1; j <= p_b.size(); ++j)
        {
            std::size_t const above = row[j];
            std::size_t const change = p_a[i - 1U] == p_b[j - 1U] ? 0U : 1U;
            row[j] =
                std::min({ row[j] + 1U, row[j - 1U] + 1U, diagonal + change });
            diagonal = above;
        }
    }
    return row.back();
}

// -----------------------------------------------------------------------------
std::string closestWord(std::string_view p_word,
                        std::vector<std::string_view> const& p_known)
{
    std::string_view closest;
    std::size_t best = p_word.size() / 3U + 1U;
    for (std::string_view known : p_known)
    {
        if (std::size_t const d = editDistance(p_word, known); d <= best)
        {
            best = d;
            closest = known;
        }
    }
    return std::string(closest);
}

// -----------------------------------------------------------------------------
std::string jsonText(std::string_view p_text)
{
    static constexpr std::string_view PLAIN = "\"\\\n\r\t";
    static constexpr std::string_view LETTERS = "\"\\nrt";
    std::string text = "\"";
    for (char const c : p_text)
    {
        if (auto const at = PLAIN.find(c); at != std::string_view::npos)
        {
            text += '\\';
            text += LETTERS[at];
        }
        else if (static_cast<unsigned char>(c) < 0x20U)
        {
            char code[8];
            std::snprintf(
                code, sizeof(code), "\\u%04x", static_cast<unsigned>(c));
            text += code;
        }
        else
        {
            text += c;
        }
    }
    return text + "\"";
}

// -----------------------------------------------------------------------------
std::string formatNumber(double p_value, int p_digits)
{
    char text[40];
    std::snprintf(text, sizeof(text), "%.*g", p_digits, p_value);
    return text;
}

// -----------------------------------------------------------------------------
std::string jsonNumber(double p_value, int p_digits)
{
    return std::isfinite(p_value) ? formatNumber(p_value, p_digits) : "null";
}

} // namespace robotik
