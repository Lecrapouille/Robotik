// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file TreeText.hpp
//! Writes the behavior tree of a plan as the text BlackThorn reads, and
//! registers the leaves that ask the executor a question ("Done already?").
//! Private to the core.
//!
//! Why a text and not nodes: the same text goes in the reports and in the
//! simulator, so what a person reads is what runs.
//!
//! @par Contract
//! - Promises: the indentation and the quotes are right; the caller writes
//!   names and children only.
//! - Not real time: it runs when a plan arrives, and allocates.
// ****************************************************************************

#pragma once

#include "BlackThorn/BlackThorn.hpp"

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A tree in the making.
//!
//! @code
//! TreeText text(factory);
//! text.tree("BehaviorTree", [&] {
//!     text.node("Sequence", "Plan", [&] {
//!         text.leaf("Free?", [&] { return isFree(); });
//!         text.action("Grasp(red_cube)");
//!     });
//! });
//! bt::Builder::fromText(factory, text.get(), blackboard);
//! @endcode
// ****************************************************************************
class TreeText
{
public:

    using Content = std::function<void()>;
    using Parameters = std::vector<std::pair<std::string, std::string>>;

    //! @param p_factory Receives the leaves; it outlives the trees.
    explicit TreeText(bt::NodeFactory& p_factory) : m_factory(p_factory) {}

    //! Writes the one node of a tree.
    void tree(std::string const& p_key, Content const& p_node)
    {
        line(p_key + ":");
        m_item = false;
        p_node();
    }

    //! Writes the subtrees, each one with @ref tree.
    void subtrees(Content const& p_trees)
    {
        line("SubTrees:");
        m_indent = 2U;
        p_trees();
        m_indent = 0U;
    }

    //! Writes a node and its children.
    //! @param p_name Its title; empty: none.
    //! @param p_options Its other keys, @c "success_on_all: true".
    //! @param p_list Key of the children.
    void node(std::string const& p_type,
              std::string const& p_name,
              Content const& p_children,
              std::vector<std::string> const& p_options = {},
              std::string const& p_list = "children")
    {
        open(p_type, p_name);
        for (std::string const& option : p_options)
        {
            line("    " + option);
        }
        line("    " + p_list + ":");
        bool const item = std::exchange(m_item, true);
        m_indent += 6U;
        p_children();
        m_indent -= 6U;
        m_item = item;
    }

    //! Writes an action: a skill, or a leaf registered already.
    void action(std::string const& p_name)
    {
        open("Action", p_name);
    }

    //! Writes an action that calls @p p_ask at each tick.
    void leaf(std::string const& p_name, std::function<bt::Status()> p_ask)
    {
        m_factory.registerNode(
            p_name,
            [ask = std::move(p_ask)]()
            { return std::make_unique<bt::CallbackLeaf>(ask); });
        action(p_name);
    }

    //! Writes the call of a subtree.
    void call(std::string const& p_name,
              std::string const& p_reference,
              Parameters const& p_parameters)
    {
        open("SubTree", p_name);
        line("    reference: " + p_reference);
        if (!p_parameters.empty())
        {
            line("    parameters:");
        }
        for (auto const& [key, value] : p_parameters)
        {
            line("      " + key + ": " + quoted(value));
        }
    }

    //! @return The text.
    [[nodiscard]] std::string const& get() const
    {
        return m_text;
    }

private:

    // -------------------------------------------------------------------------
    static std::string quoted(std::string const& p_text)
    {
        std::string result = "\"";
        for (char const c : p_text)
        {
            result += c == '"' || c == '\\' ? "\\" : "";
            result += c;
        }
        return result + "\"";
    }

    // -------------------------------------------------------------------------
    void line(std::string const& p_text)
    {
        m_text += std::string(m_indent, ' ') + p_text + "\n";
    }

    // -------------------------------------------------------------------------
    void open(std::string const& p_type, std::string const& p_name)
    {
        line((m_item ? "- " : "  ") + p_type + ":");
        if (!p_name.empty())
        {
            line("    name: " + quoted(p_name));
        }
    }

    bt::NodeFactory& m_factory;
    std::string m_text;
    std::size_t m_indent = 0U;
    bool m_item = false; //!< The next node is an item of a list.
};

} // namespace robotik
