// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "TreeFile.hpp"

#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include "BlackThorn/Blackboard/Serializer.hpp"
#include "BlackThorn/Builder/Yaml.hpp"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <optional>
#include <utility>
#include <vector>

//! A tree that calls itself stops here.
static constexpr int MAX_SUBTREE_DEPTH = 32;

namespace robotik
{

// ****************************************************************************
//! What the walk of a tree finds.
// ****************************************************************************
struct TreeTexts
{
    //! Conditions written as text: @c "(approaching ${person})".
    std::vector<std::string> conditions;
    //! Actions with a key: @c "Detect(${object})".
    std::vector<std::string> actions;
    //! Keys that a node writes during the run.
    std::vector<std::string> written;
};

// -----------------------------------------------------------------------------
//! Adds a text once.
static void addOnce(std::vector<std::string>& p_texts, std::string p_text)
{
    if (std::ranges::find(p_texts, p_text) == p_texts.end())
    {
        p_texts.push_back(std::move(p_text));
    }
}

// -----------------------------------------------------------------------------
//! Reads the name of a node, or an empty text.
static std::string nameOf(bt::YamlNode const& p_node,
                          char const* p_key = "name")
{
    if (!p_node.isMap())
    {
        return {};
    }
    bt::YamlNode const name = p_node.child(p_key);
    return name.valid() && name.isScalar() ? name.scalar() : std::string();
}

// -----------------------------------------------------------------------------
//! Calls @p p_visit(type, content) for each node under @p p_node, in depth.
template <typename Visit>
static void walk(bt::YamlNode const& p_node, Visit const& p_visit)
{
    if (p_node.isMap())
    {
        p_node.forEachMap(
            [&p_visit](std::string_view p_key, bt::YamlNode p_child)
            {
                p_visit(p_key, p_child);
                walk(p_child, p_visit);
            });
    }
    else if (p_node.isSeq())
    {
        p_node.forEachSeq([&p_visit](bt::YamlNode p_item)
                          { walk(p_item, p_visit); });
    }
}

// -----------------------------------------------------------------------------
//! Finds the texts of a file.
static TreeTexts collect(bt::YamlNode const& p_root)
{
    TreeTexts texts;
    walk(p_root,
         [&texts](std::string_view p_type, bt::YamlNode const& p_node)
         {
             if (p_type == "SetBlackboard")
             {
                 addOnce(texts.written, nameOf(p_node, "key"));
                 return;
             }
             std::string name = nameOf(p_node);
             if (p_type == "Condition" && name.starts_with('('))
             {
                 addOnce(texts.conditions, std::move(name));
             }
             else if (p_type == "Action" &&
                      name.find("${") != std::string::npos)
             {
                 addOnce(texts.actions, std::move(name));
             }
         });
    return texts;
}

// ****************************************************************************
//! Follows a tree with the values known at the load, through the parameters
//! of its subtrees, and checks the skills these values name.
// ****************************************************************************
class ActionChecker
{
public:

    // -----------------------------------------------------------------------------
    ActionChecker(bt::YamlNode p_root,
                  SkillScheduler const& p_skills,
                  std::vector<std::string> const& p_written)
        : m_root(std::move(p_root)), m_skills(p_skills), m_written(p_written)
    {
    }

    // -----------------------------------------------------------------------------
    //! @return The first action that names no skill, or an empty text.
    std::string check(TreeArguments const& p_values)
    {
        visit(m_root.child("BehaviorTree"), p_values, 0U);
        return std::exchange(m_error, {});
    }

private:

    // -----------------------------------------------------------------------------
    void visit(bt::YamlNode const& p_node,
               TreeArguments const& p_values,
               std::size_t p_depth)
    {
        if (!p_node.valid() || p_depth > MAX_SUBTREE_DEPTH)
        {
            return;
        }
        walk(p_node,
             [&](std::string_view p_type, bt::YamlNode const& p_content)
             {
                 if (p_type == "Action")
                 {
                     checkAction(nameOf(p_content), p_values);
                 }
                 else if (p_type == "SubTree")
                 {
                     enter(p_content, p_values, p_depth);
                 }
             });
    }

    // -----------------------------------------------------------------------------
    //! A subtree sees the keys of its parent, and its own parameters.
    void enter(bt::YamlNode const& p_node,
               TreeArguments p_values,
               std::size_t p_depth)
    {
        std::string const reference = nameOf(p_node, "reference");
        if (reference.empty() || !m_root.child("SubTrees").valid())
        {
            return; // BlackThorn tells it.
        }
        TreeArguments const outside = p_values;
        bt::YamlNode const parameters = p_node.child("parameters");
        if (parameters.valid() && parameters.isMap())
        {
            parameters.forEachMap(
                [&](std::string_view p_key, bt::YamlNode p_value)
                {
                    std::string const key(p_key);
                    p_values.erase(key);
                    if (auto value = replace(p_value.scalar(), outside))
                    {
                        p_values[key] = std::move(*value);
                    }
                });
        }
        visit(
            m_root.child("SubTrees").child(reference), p_values, p_depth + 1U);
    }

    // -----------------------------------------------------------------------------
    //! The text with its keys replaced; nothing when one is not known yet.
    [[nodiscard]] std::optional<std::string>
    replace(std::string const& p_text, TreeArguments const& p_values) const
    {
        return replaceKeys(
            p_text,
            [&](std::string const& p_key) -> std::optional<std::string>
            {
                auto const value = p_values.find(p_key);
                bool const changes =
                    std::ranges::find(m_written, p_key) != m_written.end();
                return value == p_values.end() || changes
                           ? std::nullopt
                           : std::optional<std::string>(value->second);
            });
    }

    // -----------------------------------------------------------------------------
    void checkAction(std::string const& p_name, TreeArguments const& p_values)
    {
        if (!m_error.empty() || p_name.find("${") == std::string::npos)
        {
            return;
        }
        std::optional<std::string> const skill = replace(p_name, p_values);
        if (skill && m_skills.find(*skill) == NO_SKILL)
        {
            m_error =
                "Action '" + p_name + "': there is no skill '" + *skill + "'";
        }
    }

    bt::YamlNode m_root;
    SkillScheduler const& m_skills;
    std::vector<std::string> const& m_written;
    std::string m_error;
};

// -----------------------------------------------------------------------------
//! The values known at the load: the @c Blackboard section, then the
//! arguments. A value that is not a text, or is empty, is left out: a node
//! writes it later.
static TreeArguments knownValues(bt::YamlNode const& p_root,
                                 TreeArguments const& p_arguments)
{
    TreeArguments values;
    bt::YamlNode const section = p_root.child("Blackboard");
    if (section.valid() && section.isMap())
    {
        section.forEachMap(
            [&values](std::string_view p_key, bt::YamlNode p_value)
            {
                if (p_value.isScalar() && !p_value.scalar().empty())
                {
                    values[std::string(p_key)] = p_value.scalar();
                }
            });
    }
    for (auto const& [key, value] : p_arguments)
    {
        values[key] = value;
    }
    return values;
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<bt::Tree>>
loadTreeFile(std::filesystem::path const& p_file,
             TreeNames const& p_names,
             TreeArguments const& p_arguments,
             bool p_strict)
{
    std::string const where = "Behavior tree '" + p_file.string() + "': ";
    std::ifstream stream(p_file);
    if (!stream)
    {
        return failure(where + "cannot read the file");
    }
    std::string const text(std::istreambuf_iterator<char>(stream), {});
    auto parsed = bt::TreeDocument::parseText(text);
    if (!parsed)
    {
        return failure(where + parsed.getError());
    }
    bt::TreeDocument const& document = *parsed.getValue();
    bt::YamlNode const root = document.yaml().root();
    for (auto const& [key, value] : p_arguments)
    {
        bool const declared = document.hasBlackboardSection() &&
                              root.child("Blackboard").hasKey(key);
        if (p_strict && !declared &&
            text.find("${" + key + "}") == std::string::npos)
        {
            return failure(where + "the argument '" + key +
                           "' is not used by the tree");
        }
    }
    TreeTexts const texts = collect(root);
    if (Result<void> const known = registerConditions(p_names.factory,
                                                      texts.conditions,
                                                      p_names.vocabulary,
                                                      p_names.metrics);
        !known)
    {
        return failure(where + known.error());
    }
    if (Result<void> const known = registerSkillPatterns(
            p_names.factory, p_names.skills, texts.actions);
        !known)
    {
        return failure(where + known.error());
    }
    if (std::string const error =
            ActionChecker(root, p_names.skills, texts.written)
                .check(knownValues(root, p_arguments));
        !error.empty())
    {
        return failure(where + error);
    }

    // The arguments come after the section of the file and before the nodes:
    // a subtree copies its parameters when it is built.
    auto board = std::make_shared<bt::Blackboard>();
    if (document.hasBlackboardSection())
    {
        bt::BlackboardSerializer::load(
            *board, root.child("Blackboard"), board.get());
    }
    for (auto const& [key, value] : p_arguments)
    {
        board->set(key, value);
    }
    bt::BuilderOptions options;
    options.mergeBlackboard = false;
    auto built = document.instantiate(p_names.factory, board, options);
    if (!built)
    {
        return failure(where + built.getError());
    }
    return std::unique_ptr<bt::Tree>(std::move(built.getValue()));
}

} // namespace robotik
