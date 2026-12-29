// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "runtime/Common/SExpression.hpp"

#include <algorithm>
#include <utility>

namespace robotik
{

namespace
{

//! Reads an S-expression by recursive descent over a text.
class SExpressionReader
{
public:

    // -----------------------------------------------------------------------------
    //! @param p_text Text to read; it must outlive the reader.
    //! @param p_empty_lists @c () is a list.
    SExpressionReader(std::string_view p_text, bool p_empty_lists)
        : m_text(p_text), m_empty_lists(p_empty_lists)
    {
    }

    // -----------------------------------------------------------------------------
    //! Reads the whole text as one expression.
    //! @return The expression, or "column N: why".
    Result<SExpression> readAll()
    {
        skipBlanks();
        if (m_at == m_text.size())
        {
            return fail(m_at, "empty condition");
        }
        ROBOTIK_TRY_LET(expression, read());
        skipBlanks();
        if (m_at != m_text.size())
        {
            return fail(m_at,
                        m_text[m_at] == ')'
                            ? "one ')' too many"
                            : "one expression only (put several in (and ...))");
        }
        return expression;
    }

private:

    // -----------------------------------------------------------------------------
    //! The error of the character at @p_offset: its column, or its line in a
    //! text of several lines.
    [[nodiscard]] Failure fail(std::size_t p_offset,
                               std::string const& p_why) const
    {
        bool const lines = m_text.find('\n') != std::string_view::npos;
        auto const place =
            lines ? std::ranges::count(m_text.substr(0U, p_offset), '\n')
                  : static_cast<std::ptrdiff_t>(p_offset);
        return failure((lines ? "line " : "column ") +
                       std::to_string(place + 1) + ": " + p_why);
    }

    // -----------------------------------------------------------------------------
    //! True for a character that ends a word.
    static bool separator(char p_char)
    {
        return p_char == ' ' || p_char == '\t' || p_char == '\n' ||
               p_char == '\r' || p_char == '(' || p_char == ')' ||
               p_char == '"' || p_char == ';';
    }

    // -----------------------------------------------------------------------------
    //! Skips spaces and comments.
    void skipBlanks()
    {
        while (m_at < m_text.size())
        {
            char const c = m_text[m_at];
            if (c == ';')
            {
                while (m_at < m_text.size() && m_text[m_at] != '\n')
                {
                    ++m_at;
                }
            }
            else if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
            {
                ++m_at;
            }
            else
            {
                return;
            }
        }
    }

    // -----------------------------------------------------------------------------
    //! Reads the expression that starts at the cursor (blanks skipped).
    Result<SExpression> read()
    {
        SExpression node;
        node.begin = m_at;
        char const c = m_text[m_at];
        if (c == '(')
        {
            node.kind = SExpression::Kind::List;
            ++m_at;
            skipBlanks();
            while (m_at < m_text.size() && m_text[m_at] != ')')
            {
                ROBOTIK_TRY_LET(item, read());
                node.items.push_back(std::move(item));
                skipBlanks();
            }
            if (m_at == m_text.size())
            {
                return fail(node.begin, "this '(' is not closed");
            }
            if (node.items.empty() && !m_empty_lists)
            {
                return fail(node.begin, "empty list ()");
            }
            ++m_at;
        }
        else if (c == ')')
        {
            return fail(m_at, "')' without '('");
        }
        else if (c == '"')
        {
            node.kind = SExpression::Kind::Text;
            ++m_at;
            std::size_t const close = m_text.find('"', m_at);
            if (close == std::string_view::npos)
            {
                return fail(node.begin, "this '\"' is not closed");
            }
            node.text = std::string(m_text.substr(m_at, close - m_at));
            m_at = close + 1U;
        }
        else
        {
            while (m_at < m_text.size() && !separator(m_text[m_at]))
            {
                ++m_at;
            }
            node.text =
                std::string(m_text.substr(node.begin, m_at - node.begin));
        }
        node.end = m_at;
        return node;
    }

    //! Source text.
    std::string_view m_text;
    bool m_empty_lists;
    //! Cursor in the text.
    std::size_t m_at = 0U;
};

} // namespace

// -----------------------------------------------------------------------------
Result<SExpression> parseSExpression(std::string_view p_text,
                                     bool p_empty_lists)
{
    return SExpressionReader(p_text, p_empty_lists).readAll();
}

} // namespace robotik
