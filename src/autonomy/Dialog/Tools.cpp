// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/Tools.hpp"

#include "runtime/Common/Text.hpp"

#include <cctype>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
char const* toString(ParamType p_type)
{
    switch (p_type)
    {
        case ParamType::Text:
            return "text";
        case ParamType::Integer:
            return "integer";
        case ParamType::Number:
            return "number";
        case ParamType::Boolean:
            return "boolean";
        case ParamType::Time:
            return "time";
        case ParamType::Entity:
            return "entity";
        case ParamType::Choice:
            return "choice";
    }
    return "text";
}

// -----------------------------------------------------------------------------
Launch Launch::skill(std::string p_name)
{
    Launch launch;
    launch.kind = Kind::Skill;
    launch.name = std::move(p_name);
    return launch;
}

// -----------------------------------------------------------------------------
Launch Launch::achieve(Goal p_goal)
{
    Launch launch;
    launch.kind = Kind::Achieve;
    launch.goal = std::move(p_goal);
    return launch;
}

// -----------------------------------------------------------------------------
Launch Launch::achieve(Literal p_goal)
{
    return achieve(Goal{ { std::move(p_goal) }, {} });
}

// -----------------------------------------------------------------------------
Launch Launch::learn(Literal p_fact)
{
    Launch launch;
    launch.kind = Kind::Learn;
    launch.goal.literals = { std::move(p_fact) };
    return launch;
}

// -----------------------------------------------------------------------------
Launch Launch::choose(std::string p_object)
{
    Launch launch;
    launch.kind = Kind::Choose;
    launch.name = std::move(p_object);
    return launch;
}

// -----------------------------------------------------------------------------
Launch Launch::say(std::string p_text)
{
    Launch launch;
    launch.kind = Kind::Say;
    launch.text = std::move(p_text);
    return launch;
}

// -----------------------------------------------------------------------------
Launch Launch::refuse(std::string p_why)
{
    Launch launch;
    launch.kind = Kind::Refuse;
    launch.text = std::move(p_why);
    return launch;
}

// -----------------------------------------------------------------------------
//! @return @p p_text in lower case (ASCII letters only).
static std::string lower(std::string_view p_text)
{
    std::string out(p_text);
    for (char& c : out)
    {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return out;
}

namespace detail
{

// -----------------------------------------------------------------------------
std::string_view trim(std::string_view p_text)
{
    auto const space = [](char c)
    { return std::isspace(static_cast<unsigned char>(c)) != 0; };
    while (!p_text.empty() && space(p_text.front()))
    {
        p_text.remove_prefix(1U);
    }
    while (!p_text.empty() && space(p_text.back()))
    {
        p_text.remove_suffix(1U);
    }
    return p_text;
}

// -----------------------------------------------------------------------------
Result<long long> parseInteger(std::string_view p_text)
{
    std::string_view const text = trim(p_text);
    if (auto const value = toNumber<long long>(text))
    {
        return *value;
    }
    return failure("'" + std::string(text) + "' is not a whole number");
}

// -----------------------------------------------------------------------------
Result<double> parseNumber(std::string_view p_text)
{
    std::string_view const text = trim(p_text);
    if (auto const value = toNumber(text))
    {
        return *value;
    }
    return failure("'" + std::string(text) + "' is not a number");
}

// -----------------------------------------------------------------------------
Result<bool> parseBoolean(std::string_view p_text)
{
    std::string const text = lower(trim(p_text));
    for (char const* yes : { "true", "yes", "oui", "1" })
    {
        if (text == yes)
        {
            return true;
        }
    }
    for (char const* no : { "false", "no", "non", "0" })
    {
        if (text == no)
        {
            return false;
        }
    }
    return failure("'" + text + "' is not yes or no");
}

// -----------------------------------------------------------------------------
Result<std::string> parseEntity(std::string_view p_text,
                                std::string_view p_type,
                                ObjectsByType const& p_objects)
{
    std::string_view const text = trim(p_text);
    auto const found = p_objects.find(p_type);
    if (found == p_objects.end() || found->second.empty())
    {
        return failure("the robot knows no object of type '" +
                       std::string(p_type) + "'");
    }
    for (std::string const& id : found->second)
    {
        if (id == text)
        {
            return id;
        }
    }
    return failure("'" + std::string(text) + "' is not a " +
                   std::string(p_type) + ": choose " + choiceOf(found->second));
}

// -----------------------------------------------------------------------------
Result<std::size_t> parseChoice(std::string_view p_text,
                                std::span<std::string const> p_choices)
{
    std::string const text = lower(trim(p_text));
    for (std::size_t i = 0U; i < p_choices.size(); ++i)
    {
        if (lower(p_choices[i]) == text)
        {
            return i;
        }
    }
    return failure("'" + std::string(trim(p_text)) + "' is not one of " +
                   choiceOf(p_choices));
}

// -----------------------------------------------------------------------------
std::optional<std::string_view> textOf(ParamSpec const& p_spec,
                                       ToolArgs const& p_args)
{
    if (p_spec.constant)
    {
        return std::string_view(*p_spec.constant);
    }
    auto const found = p_args.find(p_spec.name);
    if (found != p_args.end() && !trim(found->second).empty())
    {
        return std::string_view(found->second);
    }
    if (p_spec.fallback)
    {
        return std::string_view(*p_spec.fallback);
    }
    return std::nullopt;
}

} // namespace detail

// -----------------------------------------------------------------------------
void DialogTools::add(ToolSpec p_spec,
                      Invoker p_invoke,
                      std::vector<Checker> p_checkers)
{
    if (p_spec.name.empty())
    {
        throw std::logic_error("DialogTools::bind: a tool needs a name");
    }
    if (findSpec(p_spec.name) != nullptr)
    {
        throw std::logic_error("DialogTools::bind: the tool '" + p_spec.name +
                               "' is already bound");
    }
    for (std::size_t i = 0U; i < p_spec.params.size(); ++i)
    {
        std::string const& name = p_spec.params[i].name;
        if (name.empty())
        {
            throw std::logic_error("DialogTools::bind: argument " +
                                   std::to_string(i) + " of '" + p_spec.name +
                                   "' has no name");
        }
        for (std::size_t j = 0U; j < i; ++j)
        {
            if (p_spec.params[j].name == name)
            {
                throw std::logic_error("DialogTools::bind: '" + p_spec.name +
                                       "' has two arguments named '" + name +
                                       "'");
            }
        }
    }
    m_tools.push_back(
        { std::move(p_spec), std::move(p_invoke), std::move(p_checkers) });
}

// -----------------------------------------------------------------------------
//! Makes each argument an entity of its PDDL type.
//! @return One check per argument: an object the robot knows.
static std::vector<DialogTools::Checker>
entityCheckers(std::vector<ParamSpec>& p_params, std::string const& p_name)
{
    std::vector<DialogTools::Checker> checkers;
    for (ParamSpec& param : p_params)
    {
        if (param.kind.empty())
        {
            throw std::logic_error("DialogTools: the argument '" + param.name +
                                   "' of '" + p_name + "' has no PDDL type");
        }
        param.type = ParamType::Entity;
        checkers.push_back(
            [kind = param.kind](std::string_view p_text,
                                ObjectsByType const& p_objects) -> Result<void>
            {
                ROBOTIK_TRY(detail::parseEntity(p_text, kind, p_objects));
                return success();
            });
    }
    return checkers;
}

// -----------------------------------------------------------------------------
void DialogTools::bindFact(std::string p_name,
                           std::string p_description,
                           std::string p_predicate,
                           std::vector<ParamSpec> p_params)
{
    std::vector<Checker> checkers = entityCheckers(p_params, p_name);
    ToolSpec spec{ std::move(p_name),
                   std::move(p_description),
                   std::move(p_params) };
    Invoker invoker = [predicate = std::move(p_predicate)](
                          std::span<ParamSpec const> p_specs,
                          ToolArgs const& p_args,
                          ObjectsByType const& p_objects,
                          std::span<std::string const>) -> Result<Launch>
    {
        Atom atom{ predicate, {} };
        for (ParamSpec const& param : p_specs)
        {
            std::optional<std::string_view> const text =
                detail::textOf(param, p_args);
            if (!text)
            {
                return failure("the " + param.name + " is not said");
            }
            std::string id;
            ROBOTIK_TRY_ASSIGN(
                id, detail::parseEntity(*text, param.kind, p_objects));
            atom.args.push_back(std::move(id));
        }
        return Launch::learn(Literal{ std::move(atom) });
    };
    add(std::move(spec), std::move(invoker), std::move(checkers));
}

// -----------------------------------------------------------------------------
void DialogTools::bindGoal(std::string p_name,
                           std::string p_description,
                           std::string p_predicate,
                           std::vector<ParamSpec> p_params)
{
    std::vector<Checker> checkers = entityCheckers(p_params, p_name);
    ToolSpec spec{
        std::move(p_name), std::move(p_description), std::move(p_params), true
    };
    Invoker invoker =
        [predicate = std::move(p_predicate)](
            std::span<ParamSpec const> p_specs,
            ToolArgs const& p_args,
            ObjectsByType const& p_objects,
            std::span<std::string const> p_waived) -> Result<Launch>
    {
        Atom atom{ predicate, {} };
        Goal goal;
        for (ParamSpec const& param : p_specs)
        {
            bool const waived =
                !param.constant &&
                std::find(p_waived.begin(), p_waived.end(), param.name) !=
                    p_waived.end();
            std::optional<std::string_view> const text =
                waived ? std::nullopt : detail::textOf(param, p_args);
            if (!text)
            {
                // Open: the planner chooses any object of the type.
                goal.variables.push_back({ param.name, param.kind });
                atom.args.push_back("?" + param.name);
                continue;
            }
            ROBOTIK_TRY_LET(id,
                            detail::parseEntity(*text, param.kind, p_objects));
            atom.args.push_back(std::move(id));
        }
        goal.literals.push_back(Literal{ std::move(atom) });
        return Launch::achieve(std::move(goal));
    };
    add(std::move(spec), std::move(invoker), std::move(checkers));
}

// -----------------------------------------------------------------------------
void DialogTools::bindChoice(std::string p_name,
                             std::string p_description,
                             ParamSpec p_param,
                             bool p_any)
{
    std::vector<ParamSpec> params{ std::move(p_param) };
    std::vector<Checker> checkers = entityCheckers(params, p_name);
    ToolSpec spec{ .name = std::move(p_name),
                   .description = std::move(p_description),
                   .params = std::move(params),
                   .accepts_waived = p_any,
                   .answers_only = true };
    Invoker invoker = [](std::span<ParamSpec const> p_specs,
                         ToolArgs const& p_args,
                         ObjectsByType const& p_objects,
                         std::span<std::string const>) -> Result<Launch>
    {
        std::optional<std::string_view> const text =
            detail::textOf(p_specs.front(), p_args);
        if (!text)
        {
            return Launch::choose({});
        }
        ROBOTIK_TRY_LET(
            id, detail::parseEntity(*text, p_specs.front().kind, p_objects));
        return Launch::choose(std::move(id));
    };
    add(std::move(spec), std::move(invoker), std::move(checkers));
}

// -----------------------------------------------------------------------------
DialogTools::Entry const& DialogTools::require(std::string_view p_tool) const
{
    for (Entry const& entry : m_tools)
    {
        if (entry.spec.name == p_tool)
        {
            return entry;
        }
    }
    throw std::logic_error("DialogTools: no tool named '" +
                           std::string(p_tool) + "'");
}

// -----------------------------------------------------------------------------
ToolSpec const* DialogTools::findSpec(std::string_view p_tool) const
{
    for (Entry const& entry : m_tools)
    {
        if (entry.spec.name == p_tool)
        {
            return &entry.spec;
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
void DialogTools::keywords(std::string_view p_tool,
                           std::vector<std::string> p_words)
{
    Entry const& entry = require(p_tool);
    for (ParamSpec const& param : entry.spec.params)
    {
        if (param.required && !param.fallback)
        {
            throw std::logic_error("DialogTools::keywords: '" +
                                   std::string(p_tool) +
                                   "' needs the argument '" + param.name +
                                   "': a keyword cannot give it");
        }
    }
    for (std::string& word : p_words)
    {
        m_keywords.emplace_back(lower(detail::trim(word)), std::string(p_tool));
    }
}

// -----------------------------------------------------------------------------
//! @return True when @p p_word stands in @p p_sentence as a whole word.
static bool holdsWord(std::string_view p_sentence, std::string_view p_word)
{
    if (p_word.empty())
    {
        return false;
    }
    auto const letter = [](char c)
    {
        // A byte of a UTF-8 letter (é) counts as a letter.
        return std::isalnum(static_cast<unsigned char>(c)) != 0 ||
               (static_cast<unsigned char>(c) & 0x80U) != 0U;
    };
    std::size_t start = p_sentence.find(p_word);
    while (start != std::string_view::npos)
    {
        std::size_t const end = start + p_word.size();
        bool const before = start == 0U || !letter(p_sentence[start - 1U]);
        bool const after = end == p_sentence.size() || !letter(p_sentence[end]);
        if (before && after)
        {
            return true;
        }
        start = p_sentence.find(p_word, start + 1U);
    }
    return false;
}

// -----------------------------------------------------------------------------
std::string DialogTools::matchKeyword(std::string_view p_sentence) const
{
    std::string const sentence = lower(p_sentence);
    for (auto const& [word, tool] : m_keywords)
    {
        if (holdsWord(sentence, word))
        {
            return tool;
        }
    }
    return {};
}

// -----------------------------------------------------------------------------
std::vector<ToolProblem>
DialogTools::check(std::string_view p_tool,
                   ToolArgs const& p_args,
                   ObjectsByType const& p_objects,
                   std::span<std::string const> p_waived) const
{
    Entry const& entry = require(p_tool);
    std::vector<ToolProblem> problems;
    for (std::size_t i = 0U; i < entry.spec.params.size(); ++i)
    {
        ParamSpec const& param = entry.spec.params[i];
        std::optional<std::string_view> const text =
            detail::textOf(param, p_args);
        std::vector<std::string> choices = param.choices;
        if (param.type == ParamType::Entity)
        {
            auto const found = p_objects.find(param.kind);
            if (found != p_objects.end())
            {
                choices = found->second;
            }
        }
        if (!text)
        {
            bool const waived =
                std::find(p_waived.begin(), p_waived.end(), param.name) !=
                p_waived.end();
            if (param.required && !waived)
            {
                problems.push_back({ ToolProblem::Kind::Missing,
                                     param.name,
                                     "the " + param.name + " is not said",
                                     std::move(choices) });
            }
            continue;
        }
        Result<void> const valid = entry.checkers[i](*text, p_objects);
        if (!valid)
        {
            problems.push_back({ ToolProblem::Kind::Invalid,
                                 param.name,
                                 valid.error(),
                                 std::move(choices) });
        }
    }
    return problems;
}

// -----------------------------------------------------------------------------
Result<Launch> DialogTools::call(std::string_view p_tool,
                                 ToolArgs const& p_args,
                                 ObjectsByType const& p_objects,
                                 std::span<std::string const> p_waived) const
{
    ToolSpec const* spec = findSpec(p_tool);
    if (spec == nullptr)
    {
        return failure("the robot has no tool named '" + std::string(p_tool) +
                       "'");
    }
    Entry const& entry = require(p_tool);
    for (ParamSpec const& param : entry.spec.params)
    {
        auto const said = p_args.find(param.name);
        if (param.constant && said != p_args.end() &&
            !detail::trim(said->second).empty() &&
            lower(detail::trim(said->second)) != lower(*param.constant))
        {
            return failure("the " + param.name + " is always " +
                           *param.constant + ", not " + said->second);
        }
    }
    return entry.invoke(entry.spec.params, p_args, p_objects, p_waived);
}

// -----------------------------------------------------------------------------
Result<void> DialogTools::setFallback(std::string_view p_tool,
                                      std::string_view p_param,
                                      std::string p_value,
                                      ObjectsByType const& p_objects)
{
    return setValue(p_tool, p_param, p_value, p_objects, &ParamSpec::fallback);
}

// -----------------------------------------------------------------------------
Result<void> DialogTools::setConstant(std::string_view p_tool,
                                      std::string_view p_param,
                                      std::string p_value,
                                      ObjectsByType const& p_objects)
{
    return setValue(p_tool, p_param, p_value, p_objects, &ParamSpec::constant);
}

// -----------------------------------------------------------------------------
Result<void>
DialogTools::setValue(std::string_view p_tool,
                      std::string_view p_param,
                      std::string const& p_value,
                      ObjectsByType const& p_objects,
                      std::optional<std::string> ParamSpec::* p_field)
{
    for (Entry& entry : m_tools)
    {
        if (entry.spec.name != p_tool)
        {
            continue;
        }
        for (std::size_t i = 0U; i < entry.spec.params.size(); ++i)
        {
            ParamSpec& param = entry.spec.params[i];
            if (param.name != p_param)
            {
                continue;
            }
            ROBOTIK_TRY(within("the value of '" + std::string(p_param) +
                                   "' of '" + std::string(p_tool) + "'",
                               entry.checkers[i](p_value, p_objects)));
            param.*p_field = p_value;
            return success();
        }
        return failure("the tool '" + std::string(p_tool) +
                       "' has no argument '" + std::string(p_param) +
                       "' (it has: " +
                       joined(entry.spec.params, ", ", &ParamSpec::name) + ")");
    }
    return failure("no tool named '" + std::string(p_tool) + "'");
}

// -----------------------------------------------------------------------------
std::vector<ToolSpec>
DialogTools::getSpecs(ObjectsByType const& p_objects) const
{
    std::vector<ToolSpec> specs;
    specs.reserve(m_tools.size());
    for (Entry const& entry : m_tools)
    {
        ToolSpec spec = entry.spec;
        for (ParamSpec& param : spec.params)
        {
            if (param.type == ParamType::Entity)
            {
                auto const found = p_objects.find(param.kind);
                param.choices = (found != p_objects.end())
                                    ? found->second
                                    : std::vector<std::string>{};
            }
            if (param.constant)
            {
                param.choices = { *param.constant };
                param.description +=
                    std::string(param.description.empty() ? "" : ". ") +
                    "Always " + *param.constant +
                    ": when the person wants another one, do not call this "
                    "tool, say that you cannot";
            }
        }
        specs.push_back(std::move(spec));
    }
    return specs;
}

} // namespace robotik
