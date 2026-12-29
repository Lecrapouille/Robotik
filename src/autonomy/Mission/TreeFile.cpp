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
#include <functional>
#include <iterator>
#include <optional>
#include <set>
#include <span>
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
    //! Actions: @c "Home", @c "Detect(${object})".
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
             else if (p_type == "Action")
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
    //! @param p_exists Tells whether a skill has this name.
    ActionChecker(bt::YamlNode p_root,
                  std::function<bool(std::string const&)> p_exists,
                  std::vector<std::string> const& p_written)
        : m_root(std::move(p_root)),
          m_exists(std::move(p_exists)),
          m_written(p_written)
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
        if (!skill || m_known.contains(*skill))
        {
            return;
        }
        if (m_exists(*skill))
        {
            m_known.insert(*skill);
        }
        else
        {
            m_error =
                "Action '" + p_name + "': there is no skill '" + *skill + "'";
        }
    }

    bt::YamlNode m_root;
    std::function<bool(std::string const&)> m_exists;
    std::set<std::string, std::less<>> m_known; //!< Skills found already.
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

//! A tree file read, its conditions and its skills known to the factory.
struct TreeSource
{
    std::string text;
    std::shared_ptr<bt::TreeDocument> document;
    TreeTexts names; //!< What it names.
};

// -----------------------------------------------------------------------------
//! Reads a tree file and registers what it names.
static Result<TreeSource> readTree(std::filesystem::path const& p_file,
                                   TreeNames const& p_names)
{
    std::ifstream stream(p_file);
    if (!stream)
    {
        return failure("cannot read the file");
    }
    TreeSource source;
    source.text.assign(std::istreambuf_iterator<char>(stream), {});
    auto parsed = bt::TreeDocument::parseText(source.text);
    if (!parsed)
    {
        return failure(parsed.getError());
    }
    source.document = std::move(parsed.getValue());
    source.names = collect(source.document->yaml().root());
    ROBOTIK_TRY(registerConditions(p_names.factory,
                                   source.names.conditions,
                                   p_names.vocabulary,
                                   p_names.metrics));
    ROBOTIK_TRY(
        registerSkills(p_names.factory, p_names.skills, source.names.actions));
    return source;
}

// -----------------------------------------------------------------------------
//! Every argument has a use in the file.
static Result<void> checkUsed(TreeSource const& p_source,
                              TreeArguments const& p_arguments)
{
    bt::YamlNode const root = p_source.document->yaml().root();
    for (auto const& [key, value] : p_arguments)
    {
        bool const declared = p_source.document->hasBlackboardSection() &&
                              root.child("Blackboard").hasKey(key);
        if (!declared &&
            p_source.text.find("${" + key + "}") == std::string::npos)
        {
            return failure("the argument '" + key +
                           "' is not used by the tree");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Every action names a skill, for each of these arguments.
static Result<void>
checkSkills(TreeSource const& p_source,
            std::function<bool(std::string const&)> p_exists,
            std::span<TreeArguments const> p_arguments)
{
    bt::YamlNode const root = p_source.document->yaml().root();
    ActionChecker checker(root, std::move(p_exists), p_source.names.written);
    for (TreeArguments const& arguments : p_arguments)
    {
        if (std::string const error =
                checker.check(knownValues(root, arguments));
            !error.empty())
        {
            return failure(error);
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
static std::string nameOfFile(std::filesystem::path const& p_file)
{
    return "Behavior tree '" + p_file.string() + "'";
}

// -----------------------------------------------------------------------------
//! Makes the tree of a file, its keys holding these arguments.
static Result<std::unique_ptr<bt::Tree>>
buildTree(TreeSource const& p_source,
          bt::NodeFactory const& p_factory,
          TreeArguments const& p_arguments)
{
    // The arguments come after the section of the file and before the nodes:
    // a subtree copies its parameters when it is built.
    auto board = std::make_shared<bt::Blackboard>();
    if (p_source.document->hasBlackboardSection())
    {
        bt::BlackboardSerializer::load(
            *board,
            p_source.document->yaml().root().child("Blackboard"),
            board.get());
    }
    for (auto const& [key, value] : p_arguments)
    {
        board->set(key, value);
    }
    bt::BuilderOptions options;
    options.mergeBlackboard = false;
    auto built = p_source.document->instantiate(p_factory, board, options);
    if (!built)
    {
        return failure(built.getError());
    }
    return std::unique_ptr<bt::Tree>(std::move(built.getValue()));
}

// -----------------------------------------------------------------------------
Result<void> checkTreeFile(std::filesystem::path const& p_file,
                           TreeNames const& p_names,
                           std::span<TreeArguments const> p_arguments)
{
    std::string const where = nameOfFile(p_file);
    ROBOTIK_TRY_LET(source, within(where, readTree(p_file, p_names)));
    auto const could = [&](std::string const& p_skill)
    { return p_names.skills.canObtain(p_skill); };
    ROBOTIK_TRY(within(where, checkSkills(source, could, p_arguments)));
    // One tree tells what BlackThorn refuses: its shape is the same for all.
    for (TreeArguments const& arguments :
         p_arguments.first(std::min<std::size_t>(p_arguments.size(), 1U)))
    {
        ROBOTIK_TRY(
            within(where, buildTree(source, p_names.factory, arguments)));
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<bt::Tree>>
loadTreeFile(std::filesystem::path const& p_file,
             TreeNames const& p_names,
             TreeArguments const& p_arguments,
             bool p_strict)
{
    std::string const where = nameOfFile(p_file);
    ROBOTIK_TRY_LET(source, within(where, readTree(p_file, p_names)));
    if (p_strict)
    {
        ROBOTIK_TRY(within(where, checkUsed(source, p_arguments)));
    }
    // This tree runs: its skills are made now, not in the middle of the run.
    auto const exists = [&](std::string const& p_skill)
    { return p_names.skills.obtain(p_skill) != NO_SKILL; };
    ROBOTIK_TRY(within(
        where, checkSkills(source, exists, std::span(&p_arguments, 1U))));
    return within(where, buildTree(source, p_names.factory, p_arguments));
}

} // namespace robotik
