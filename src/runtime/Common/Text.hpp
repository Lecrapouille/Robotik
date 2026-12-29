// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Text.hpp
//! The words, lists and numbers of the messages and of the files we write.
//!
//! @code
//! closestWord("phse", { "phase", "at" });        // phase
//! joined(std::vector{ "left", "right" });         // left, right
//! choiceOf(std::vector{ "tea", "milk", "cola" }); // tea, milk or cola
//! jsonText("a \"b\"");                           // "a \"b\""
//! toNumber("0.5m");                               // nothing: no number
//! formatNumber(0.1);                             // 0.1
//! @endcode
//!
//! @par Contract
//! Pure functions, for the core only. They allocate: not for the control
//! cycle.
// ****************************************************************************

#pragma once

#include <charconv>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace robotik
{

// ----------------------------------------------------------------------------
//! @param p_word A word the reader does not know.
//! @param p_known Words the reader knows.
//! @return The known word closest to @p_word (a few letters changed), or
//!   empty when none is close: the "did you mean" of the error messages.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string
closestWord(std::string_view p_word,
            std::vector<std::string_view> const& p_known);

// ----------------------------------------------------------------------------
//! @param p_items The items of a message, in order.
//! @param p_between What stands between two of them.
//! @param p_name Gives the text of an item; the item itself by default.
//! @return Their texts in one line: "left, right".
// ----------------------------------------------------------------------------
template <typename Items, typename Name = std::identity>
[[nodiscard]] std::string joined(Items const& p_items,
                                 std::string_view p_between = ", ",
                                 Name p_name = {})
{
    std::string text;
    bool first = true;
    for (auto const& item : p_items)
    {
        text += first ? std::string_view() : p_between;
        text += std::invoke(p_name, item);
        first = false;
    }
    return text;
}

// ----------------------------------------------------------------------------
//! @param p_items The choices of a question or of a message.
//! @return Them in a sentence: "a, b or c".
// ----------------------------------------------------------------------------
template <typename Items>
[[nodiscard]] std::string choiceOf(Items const& p_items)
{
    std::span const items(p_items);
    if (items.empty())
    {
        return {};
    }
    std::string const last(items.back());
    return items.size() == 1U
               ? last
               : joined(items.first(items.size() - 1U)) + " or " + last;
}

// ----------------------------------------------------------------------------
//! Not named @c quoted: with a std::string, the compiler would take
//! @c std::quoted, which leaves the line breaks as they are.
//! @param p_text Any text.
//! @return It between double quotes, for JSON and YAML: @c " and @c \\ after a
//!   @c \\, the other control characters as @c \\n, @c \\t or @c \\u001f.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string jsonText(std::string_view p_text);

// ----------------------------------------------------------------------------
//! @param p_text A word of a file: "0.5", "+2", "12".
//! @return The number, when the whole word is one: "0.5m" is refused.
// ----------------------------------------------------------------------------
template <typename Number = double>
[[nodiscard]] std::optional<Number> toNumber(std::string_view p_text)
{
    if (p_text.starts_with('+'))
    {
        p_text.remove_prefix(1U);
    }
    Number value{};
    char const* const end = p_text.data() + p_text.size();
    auto const [last, error] = std::from_chars(p_text.data(), end, value);
    return error == std::errc{} && last == end ? std::optional(value)
                                               : std::nullopt;
}

// ----------------------------------------------------------------------------
//! @param p_value A number.
//! @param p_digits Most significant digits.
//! @return It as a file writes it, without useless zeros: @c 0.1, @c 1200.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string formatNumber(double p_value, int p_digits = 6);

// ----------------------------------------------------------------------------
//! @return The same for JSON, which has no infinite number: @c null.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string jsonNumber(double p_value, int p_digits = 10);

} // namespace robotik
