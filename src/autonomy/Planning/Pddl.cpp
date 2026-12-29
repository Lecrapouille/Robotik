// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Autonomy/Planning/Words.hpp"

#include "runtime/Common/SExpression.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>
#include <span>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
//! A part of a PDDL file, its words in lower case.
using Node = SExpression;

// -----------------------------------------------------------------------------
static bool isList(Node const& p_node)
{
    return p_node.kind == Node::Kind::List;
}

// -----------------------------------------------------------------------------
static bool isWord(Node const& p_node, std::string_view p_text)
{
    return p_node.kind == Node::Kind::Atom && p_node.text == p_text;
}

// -----------------------------------------------------------------------------
//! Head of a list: @c "and" for @c (and ...), empty otherwise.
static std::string_view headOf(Node const& p_node)
{
    return p_node.items.empty() ? std::string_view()
                                : std::string_view(p_node.items[0].text);
}

// ----------------------------------------------------------------------------
//! Reads a typed list: @c "a b - t c - u d" gives a:t b:t c:u d:object.
//! @c (either ...) types are read as @c object.
// ----------------------------------------------------------------------------
static std::vector<Parameter> typedList(std::vector<Node> const& p_items,
                                        std::size_t p_from)
{
    std::vector<Parameter> result;
    std::size_t pending = result.size();
    for (std::size_t i = p_from; i < p_items.size(); ++i)
    {
        Node const& item = p_items[i];
        if (isWord(item, "-") && i + 1U < p_items.size())
        {
            Node const& type = p_items[++i];
            std::string const name =
                isList(type) ? std::string("object") : type.text;
            for (std::size_t k = pending; k < result.size(); ++k)
            {
                result[k].type = name;
            }
            pending = result.size();
        }
        else if (!isList(item))
        {
            std::string name = item.text;
            if (!name.empty() && name.front() == '?')
            {
                name.erase(0, 1);
            }
            result.push_back({ std::move(name), "object" });
        }
    }
    return result;
}

// ----------------------------------------------------------------------------
//! @c (p a ?x) as an atom.
// ----------------------------------------------------------------------------
static Atom atomOf(Node const& p_node)
{
    Atom atom;
    atom.predicate = std::string(headOf(p_node));
    for (std::size_t i = 1U; i < p_node.items.size(); ++i)
    {
        atom.args.push_back(p_node.items[i].text);
    }
    return atom;
}

// -----------------------------------------------------------------------------
//! True for @c (at start ...), @c (at end ...) and @c (over all ...) of a
//! durative action; @c (at ?p ?l) is a predicate named at.
static bool isTimed(Node const& p_node)
{
    std::string_view const head = headOf(p_node);
    if (!isList(p_node) || p_node.items.size() != 3U)
    {
        return false;
    }
    return (head == "at" && (isWord(p_node.items[1], "start") ||
                             isWord(p_node.items[1], "end"))) ||
           (head == "over" && isWord(p_node.items[1], "all"));
}

// ----------------------------------------------------------------------------
//! Collects the plain effects of @p_node into @p_action. Conditional,
//! quantified and numeric effects mark the action as partial. For a durative
//! action, only @c at @c end effects are kept: they hold once it is done.
// ----------------------------------------------------------------------------
static void collectEffects(Node const& p_node, ActionSchema& p_action)
{
    std::string_view const head = headOf(p_node);
    if (!isList(p_node) || p_node.items.empty())
    {
        return;
    }
    if (head == "and")
    {
        for (std::size_t i = 1U; i < p_node.items.size(); ++i)
        {
            collectEffects(p_node.items[i], p_action);
        }
    }
    else if (isTimed(p_node))
    {
        if (isWord(p_node.items[1], "end"))
        {
            collectEffects(p_node.items[2], p_action);
        }
    }
    else if (head == "not" && p_node.items.size() == 2U &&
             isList(p_node.items[1]))
    {
        p_action.effects.push_back({ atomOf(p_node.items[1]), false });
    }
    else if (head == "forall" || head == "when" || head == "increase" ||
             head == "decrease" || head == "assign" || head == "scale-up" ||
             head == "scale-down")
    {
        p_action.partial = true;
    }
    else if (!head.empty())
    {
        p_action.effects.push_back({ atomOf(p_node), true });
    }
}

// ----------------------------------------------------------------------------
//! True for the words of a PDDL formula that are not atoms: logic,
//! time, comparison, arithmetic and assignment.
// ----------------------------------------------------------------------------
static bool connective(std::string_view p_head)
{
    static constexpr std::string_view WORDS[] = {
        "and",    "or",       "not",        "imply",      "forall",
        "exists", "when",     "at",         "over",       "=",
        "<",      ">",        "<=",         ">=",         "+",
        "-",      "*",        "/",          "increase",   "decrease",
        "assign", "scale-up", "scale-down", "preference",
    };
    return std::ranges::find(WORDS, p_head) != std::end(WORDS);
}

// -----------------------------------------------------------------------------
//! True for an atom of a formula: a predicate and its arguments, the
//! predicate @c at included.
static bool atomic(Node const& p_node)
{
    return isList(p_node) && !p_node.items.empty() && !headOf(p_node).empty() &&
           (!connective(headOf(p_node)) ||
            (headOf(p_node) == "at" && !isTimed(p_node)));
}

// ----------------------------------------------------------------------------
//! Collects the plain preconditions of @p_node into @p_action: a conjunction
//! of atoms and negated atoms (@c at @c start and @c over @c all for a
//! durative action). Anything else marks them partial.
// ----------------------------------------------------------------------------
static void collectPreconditions(Node const& p_node, ActionSchema& p_action)
{
    std::string_view const head = headOf(p_node);
    if (!isList(p_node) || p_node.items.empty())
    {
        return;
    }
    if (head == "and")
    {
        for (std::size_t i = 1U; i < p_node.items.size(); ++i)
        {
            collectPreconditions(p_node.items[i], p_action);
        }
    }
    else if (isTimed(p_node))
    {
        if (isWord(p_node.items[1], "start") || isWord(p_node.items[1], "all"))
        {
            collectPreconditions(p_node.items[2], p_action);
        }
        else
        {
            p_action.partial_preconditions = true;
        }
    }
    else if (head == "not" && p_node.items.size() == 2U &&
             atomic(p_node.items[1]))
    {
        p_action.preconditions.push_back({ atomOf(p_node.items[1]), false });
    }
    else if (atomic(p_node))
    {
        p_action.preconditions.push_back({ atomOf(p_node), true });
    }
    else
    {
        p_action.partial_preconditions = true;
    }
}

//! When a part of a formula applies.
enum class When
{
    Untimed, //!< Plain action: conditions at start, effects at end.
    Start,
    End,
    Always, //!< over all: conditions at both ends.
};

// ----------------------------------------------------------------------------
//! Every atom named in a formula, at any depth: @c (p ?a b) and
//! @c (f ?a) inside a comparison or an assignment, sorted by the phase it
//! applies to. The variable lists of @c forall / @c exists are skipped.
// ----------------------------------------------------------------------------
static void collectAtoms(Node const& p_node,
                         ActionSchema& p_action,
                         bool p_effect,
                         When p_when)
{
    if (!isList(p_node) || p_node.items.empty())
    {
        return;
    }
    std::string_view const head = headOf(p_node);
    // (at ?r ?room) is an atom; (at start φ) and (over all φ) are not.
    bool const timed =
        p_node.items.size() == 3U && !isList(p_node.items[1]) &&
        (isWord(p_node.items[1], "start") || isWord(p_node.items[1], "end") ||
         isWord(p_node.items[1], "all"));
    bool const word =
        (head == "at" || head == "over") ? timed : connective(head);
    if (head.empty())
    {
        return;
    }
    if (!word)
    {
        Atom atom = atomOf(p_node);
        auto add = [&](ActionSchema::Phase& p_phase)
        { (p_effect ? p_phase.writes : p_phase.reads).push_back(atom); };
        switch (p_when)
        {
            case When::Untimed:
                add(p_effect ? p_action.end : p_action.start);
                break;
            case When::Start:
                add(p_action.start);
                break;
            case When::End:
                add(p_action.end);
                break;
            case When::Always:
                add(p_action.start);
                add(p_action.end);
                break;
        }
        return;
    }
    if (timed)
    {
        When const when = isWord(p_node.items[1], "start") ? When::Start
                          : isWord(p_node.items[1], "end") ? When::End
                                                           : When::Always;
        collectAtoms(p_node.items[2], p_action, p_effect, when);
        return;
    }
    std::size_t const first = head == "forall" || head == "exists" ? 2U : 1U;
    for (std::size_t i = first; i < p_node.items.size(); ++i)
    {
        collectAtoms(p_node.items[i], p_action, p_effect, p_when);
    }
}

// ----------------------------------------------------------------------------
//! Reads the body of a @c :derived rule.
// ----------------------------------------------------------------------------
static Formula formulaOf(Node const& p_node)
{
    Formula formula;
    std::string_view const head = headOf(p_node);
    if (atomic(p_node))
    {
        formula.kind = Formula::Kind::Atom;
        formula.atom = atomOf(p_node);
        return formula;
    }
    std::vector<Node> const& list = p_node.items;
    auto isName = [](Node const& p_item) { return !isList(p_item); };
    if (head == "=" && list.size() == 3U && std::ranges::all_of(list, isName))
    {
        formula.kind = Formula::Kind::Equal;
        formula.atom = atomOf(p_node);
        return formula;
    }
    std::size_t first = 1U;
    if (head == "not" && list.size() == 2U)
    {
        formula.kind = Formula::Kind::Not;
    }
    else if (head == "and")
    {
        formula.kind = Formula::Kind::And;
    }
    else if (head == "or")
    {
        formula.kind = Formula::Kind::Or;
    }
    else if (head == "imply" && list.size() == 3U)
    {
        formula.kind = Formula::Kind::Imply;
    }
    else if ((head == "exists" || head == "forall") && list.size() == 3U)
    {
        formula.kind =
            head == "exists" ? Formula::Kind::Exists : Formula::Kind::Forall;
        formula.variables = typedList(list[1].items, 0U);
        first = 2U;
    }
    else
    {
        return formula;
    }
    for (std::size_t i = first; i < list.size(); ++i)
    {
        formula.parts.push_back(formulaOf(list[i]));
    }
    return formula;
}

// ----------------------------------------------------------------------------
//! Value following @p_key in a flat list (@c :parameters (...)).
// ----------------------------------------------------------------------------
static Node const* keyed(Node const& p_node, std::string_view p_key)
{
    for (std::size_t i = 0U; i + 1U < p_node.items.size(); ++i)
    {
        if (isWord(p_node.items[i], p_key))
        {
            return &p_node.items[i + 1U];
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
//! Drops leading and trailing whitespace.
static std::string trim(std::string_view p_text)
{
    static constexpr std::string_view BLANKS = " \t\r\n";
    std::size_t const first = p_text.find_first_not_of(BLANKS);
    return first == std::string_view::npos
               ? std::string()
               : std::string(p_text.substr(
                     first, p_text.find_last_not_of(BLANKS) - first + 1U));
}

// -----------------------------------------------------------------------------
bool isPddlName(std::string_view p_name)
{
    if (p_name.empty() ||
        std::isalpha(static_cast<unsigned char>(p_name.front())) == 0)
    {
        return false;
    }
    return std::ranges::all_of(
        p_name,
        [](char p_c) noexcept
        {
            return std::isalnum(static_cast<unsigned char>(p_c)) != 0 ||
                   p_c == '_' || p_c == '-';
        });
}

// -----------------------------------------------------------------------------
std::string lowerCase(std::string_view p_text)
{
    std::string result(p_text);
    std::ranges::transform(result,
                           result.begin(),
                           [](unsigned char p_c) noexcept
                           { return static_cast<char>(std::tolower(p_c)); });
    return result;
}

// -----------------------------------------------------------------------------
char const* toString(Truth p_truth)
{
    switch (p_truth)
    {
        case Truth::False:
            return "false";
        case Truth::True:
            return "true";
        case Truth::Unknown:
            return "unknown";
    }
    return "?";
}

// ----------------------------------------------------------------------------
std::string toPddl(Atom const& p_atom)
{
    std::string text = "(" + p_atom.predicate;
    for (std::string const& arg : p_atom.args)
    {
        text += " " + arg;
    }
    return text + ")";
}

// ----------------------------------------------------------------------------
std::string toString(Atom const& p_atom)
{
    return p_atom.args.empty() ? p_atom.predicate : toPddl(p_atom);
}

// ----------------------------------------------------------------------------
//! Reads the atom of a literal: @c (in red_cube box) or a bare @c hand_empty.
//! With @p p_variables an argument may be a variable, @c ?cube.
static Result<Atom>
atomOf(SExpression const& p_node, std::string_view p_text, bool p_variables)
{
    auto bad = [&](std::string const& p_why) -> Failure
    {
        return failure("'" + std::string(p_text) + "': " + p_why +
                       " (write a PDDL literal such as (in red_cube box))");
    };
    Atom atom;
    if (p_node.kind == SExpression::Kind::Atom)
    {
        if (!isPddlName(p_node.text))
        {
            return bad("bad name '" + p_node.text + "'");
        }
        atom.predicate = lowerCase(p_node.text);
        return atom;
    }
    if (p_node.kind != SExpression::Kind::List)
    {
        return bad("a literal is not a quoted text");
    }
    for (SExpression const& word : p_node.items)
    {
        bool const variable = p_variables && &word != &p_node.items.front() &&
                              word.text.starts_with('?');
        if (word.kind != SExpression::Kind::Atom ||
            !isPddlName(variable ? word.text.substr(1U) : word.text))
        {
            return bad(word.kind == SExpression::Kind::List
                           ? "nested list"
                           : "bad name '" + word.text + "'");
        }
        if (atom.predicate.empty())
        {
            atom.predicate = lowerCase(word.text);
        }
        else
        {
            atom.args.push_back(lowerCase(word.text));
        }
    }
    return atom;
}

// -----------------------------------------------------------------------------
//! Reads a literal, or a pattern with variables.
static Result<Literal> readLiteral(std::string_view p_text, bool p_variables)
{
    // The older form in(a, b) reads as two words: say how to write it.
    if (std::string const text = trim(p_text);
        !text.empty() && text.front() != '(' &&
        text.find('(') != std::string::npos)
    {
        return failure("'" + std::string(p_text) +
                       "': write a PDDL literal such as (in red_cube box), "
                       "not in(red_cube, box)");
    }
    ROBOTIK_TRY_LET(
        node,
        within("'" + std::string(p_text) + "'", parseSExpression(p_text)));
    Literal literal;
    if (node.kind == SExpression::Kind::List && !node.items.empty() &&
        node.items.front().kind == SExpression::Kind::Atom &&
        lowerCase(node.items.front().text) == "not")
    {
        if (node.items.size() != 2U)
        {
            return failure("'" + std::string(p_text) +
                           "': (not ...) takes one atom");
        }
        literal.positive = false;
        ROBOTIK_TRY_ASSIGN(literal.atom,
                           atomOf(node.items[1], p_text, p_variables));
        return literal;
    }
    ROBOTIK_TRY_ASSIGN(literal.atom, atomOf(node, p_text, p_variables));
    return literal;
}

// ----------------------------------------------------------------------------
Result<Literal> parseLiteral(std::string_view p_text)
{
    return readLiteral(p_text, false);
}

// ----------------------------------------------------------------------------
Result<Literal> parsePattern(std::string_view p_text)
{
    return readLiteral(p_text, true);
}

// ----------------------------------------------------------------------------
std::string toPddl(Literal const& p_literal)
{
    return p_literal.positive ? toPddl(p_literal.atom)
                              : "(not " + toPddl(p_literal.atom) + ")";
}

// ----------------------------------------------------------------------------
std::string toString(Literal const& p_literal)
{
    return p_literal.positive ? toString(p_literal.atom)
                              : "(not " + toString(p_literal.atom) + ")";
}

// ----------------------------------------------------------------------------
//! Reads one part of a goal: a literal, or @c (now ...) of literals.
static Result<void>
readPart(Goal& p_goal, Node const& p_part, std::string_view p_text, bool p_now)
{
    std::string_view const head = headOf(p_part);
    bool const now = head == "now" && p_part.items.size() > 1U &&
                     std::ranges::all_of(
                         p_part.items.begin() + 1, p_part.items.end(), isList);
    if ((now && !p_now) || (head == "and" && p_now))
    {
        for (Node const& part : std::span(p_part.items).subspan(1U))
        {
            ROBOTIK_TRY(readPart(p_goal, part, p_text, true));
        }
        return success();
    }
    bool const negated = head == "not" && p_part.items.size() == 2U;
    Node const& atom = negated ? p_part.items[1] : p_part;
    if (!atomic(atom))
    {
        return failure("a goal is a list of literals; for another formula, "
                       "write a :derived rule in the domain and name it here");
    }
    ROBOTIK_TRY_LET(read, atomOf(atom, p_text, true));
    (p_now ? p_goal.now : p_goal.literals)
        .push_back({ std::move(read), !negated });
    return success();
}

// -----------------------------------------------------------------------------
Result<Goal> parseGoal(std::string_view p_text)
{
    std::string const text = lowerCase(p_text);
    if (!trim(text).starts_with('('))
    {
        // hand_empty, or the older form in(a, b): it says how to write it.
        ROBOTIK_TRY_LET(literal, parsePattern(text));
        return Goal{ .literals = { std::move(literal) } };
    }
    std::string const where = "'" + std::string(p_text) + "'";
    ROBOTIK_TRY_LET(root, within(where, parseSExpression(text, true)));
    Goal goal;
    Node const* body = &root;
    if (headOf(root) == "exists")
    {
        if (root.items.size() != 3U || !isList(root.items[1]))
        {
            return failure(where +
                           ": write (exists (?cup - cup) (and ... ...))");
        }
        goal.variables = typedList(root.items[1].items, 0U);
        body = &root.items[2];
    }
    std::span<Node const> parts(body, 1U);
    if (headOf(*body) == "and")
    {
        parts = std::span(body->items).subspan(1U);
    }
    for (Node const& part : parts)
    {
        ROBOTIK_TRY(within(where, readPart(goal, part, p_text, false)));
    }
    return isEmpty(goal) ? failure(where + ": nothing to reach")
                         : Result<Goal>(std::move(goal));
}

// -----------------------------------------------------------------------------
Result<Goal> parseGoal(std::span<std::string const> p_literals)
{
    if (p_literals.size() == 1U)
    {
        return parseGoal(p_literals.front());
    }
    Goal goal;
    for (std::string const& text : p_literals)
    {
        if (lowerCase(text).starts_with("(now "))
        {
            ROBOTIK_TRY_LET(node, parseSExpression(lowerCase(text), true));
            ROBOTIK_TRY(
                within("'" + text + "'", readPart(goal, node, text, false)));
            continue;
        }
        ROBOTIK_TRY_LET(literal, parsePattern(text));
        goal.literals.push_back(std::move(literal));
    }
    return goal;
}

// -----------------------------------------------------------------------------
//! @return True when a literal has this variable (without @c ?).
static bool isNamed(std::vector<Literal> const& p_literals,
                    std::string_view p_variable)
{
    std::string const variable = "?" + std::string(p_variable);
    return std::ranges::any_of(p_literals,
                               [&variable](Literal const& p_literal)
                               {
                                   return std::ranges::find(p_literal.atom.args,
                                                            variable) !=
                                          p_literal.atom.args.end();
                               });
}

// -----------------------------------------------------------------------------
std::optional<Parameter> findSubject(Goal const& p_goal)
{
    auto const subject = std::ranges::find_if(
        p_goal.variables,
        [&p_goal](Parameter const& p_variable)
        {
            return isNamed(p_goal.now, p_variable.name) &&
                   isNamed(p_goal.literals, p_variable.name);
        });
    return subject == p_goal.variables.end() ? std::nullopt
                                             : std::optional(*subject);
}

// -----------------------------------------------------------------------------
Goal getDescription(Goal const& p_goal)
{
    Goal description{ .now = p_goal.now };
    std::ranges::copy_if(p_goal.variables,
                         std::back_inserter(description.variables),
                         [&p_goal](Parameter const& p_variable)
                         { return isNamed(p_goal.now, p_variable.name); });
    return description;
}

// -----------------------------------------------------------------------------
Goal endDescription(Goal p_goal)
{
    p_goal.now.clear();
    std::erase_if(p_goal.variables,
                  [&p_goal](Parameter const& p_variable)
                  { return !isNamed(p_goal.literals, p_variable.name); });
    return p_goal;
}

// -----------------------------------------------------------------------------
Goal choose(Goal p_goal,
            std::string_view p_variable,
            std::string const& p_object)
{
    std::string const variable = "?" + std::string(p_variable);
    for (std::vector<Literal>* const literals :
         { &p_goal.literals, &p_goal.now })
    {
        for (Literal& literal : *literals)
        {
            std::ranges::replace(literal.atom.args, variable, p_object);
        }
    }
    std::erase_if(p_goal.variables,
                  [p_variable](Parameter const& p_parameter)
                  { return p_parameter.name == p_variable; });
    if (!findSubject(p_goal))
    {
        return endDescription(std::move(p_goal));
    }
    std::erase_if(p_goal.now,
                  [](Literal const& p_literal)
                  {
                      return std::ranges::none_of(
                          p_literal.atom.args,
                          [](std::string const& p_arg)
                          { return p_arg.starts_with('?'); });
                  });
    return p_goal;
}

// -----------------------------------------------------------------------------
Goal operator&&(Goal p_left, Goal const& p_right)
{
    p_left.literals.insert(p_left.literals.end(),
                           p_right.literals.begin(),
                           p_right.literals.end());
    p_left.now.insert(p_left.now.end(), p_right.now.begin(), p_right.now.end());
    for (Parameter const& variable : p_right.variables)
    {
        if (std::ranges::find(p_left.variables, variable) ==
            p_left.variables.end())
        {
            p_left.variables.push_back(variable);
        }
    }
    return p_left;
}

// -----------------------------------------------------------------------------
Goal now(Goal p_description)
{
    std::ranges::move(p_description.literals,
                      std::back_inserter(p_description.now));
    p_description.literals.clear();
    return p_description;
}

// -----------------------------------------------------------------------------
bool isDescribed(Goal const& p_goal, std::string_view p_variable)
{
    return isNamed(p_goal.now, p_variable);
}

// -----------------------------------------------------------------------------
std::string toString(Goal const& p_goal)
{
    std::string text =
        joined(p_goal.now,
               "",
               [](Literal const& p_literal)
               { return "(now " + toPddl(p_literal) + ") and "; });
    return text + joined(p_goal.literals,
                         " and ",
                         [](Literal const& p_literal)
                         { return toString(p_literal); });
}

// ----------------------------------------------------------------------------
std::string toPddl(Goal const& p_goal)
{
    auto const formula = [](Literal const& p_literal)
    { return toPddl(p_literal); };
    std::string text = joined(p_goal.literals, " ", formula);
    if (p_goal.literals.size() != 1U)
    {
        text = "(and " + text + ")";
    }
    if (p_goal.variables.empty())
    {
        return text;
    }
    return "(exists (" +
           joined(p_goal.variables,
                  " ",
                  [](Parameter const& p_variable)
                  { return "?" + p_variable.name + " - " + p_variable.type; }) +
           ") " + text + ")";
}

// ----------------------------------------------------------------------------
std::string toPddl(GroundAction const& p_action)
{
    return toPddl(Atom{ p_action.name, p_action.args });
}

// ----------------------------------------------------------------------------
bool isA(DomainSchema const& p_schema,
         std::string_view p_type,
         std::string_view p_ancestor)
{
    std::string current(p_type);
    // The depth bound stops a cycle in a malformed hierarchy.
    for (std::size_t depth = 0U; depth <= p_schema.types.size() + 1U; ++depth)
    {
        if (current == p_ancestor || p_ancestor == "object")
        {
            return true;
        }
        auto const parent = p_schema.types.find(current);
        if (parent == p_schema.types.end() || parent->second == current)
        {
            return false;
        }
        current = parent->second;
    }
    return false;
}

// ----------------------------------------------------------------------------
//! @return The comment after @p p_begin on its line, without @c ; and the
//!   spaces around it: "resting inside the bin". Empty without.
static std::string lineComment(std::string_view p_text, std::size_t p_begin)
{
    std::size_t end = p_text.find('\n', p_begin);
    if (end == std::string_view::npos)
    {
        end = p_text.size();
    }
    std::size_t const semicolon = p_text.find(';', p_begin);
    if (semicolon == std::string_view::npos || semicolon >= end)
    {
        return {};
    }
    return trim(p_text.substr(semicolon + 1U, end - semicolon - 1U));
}

// ----------------------------------------------------------------------------
//! The types of a typed list, in order.
static std::vector<std::string> typesOf(Node const& p_node)
{
    std::vector<std::string> types;
    for (Parameter const& parameter : typedList(p_node.items, 1U))
    {
        types.push_back(parameter.type);
    }
    return types;
}

// ----------------------------------------------------------------------------
//! Reads @c (:derived (p ?x) (formula)).
static void readRule(Node const& p_section, DomainSchema& p_schema)
{
    Node const& item = p_section.items[1];
    std::string const name(headOf(item));
    PredicateSchema& predicate = p_schema.predicates[name];
    predicate.name = name;
    predicate.derived = true;
    if (predicate.types.empty())
    {
        predicate.types = typesOf(item);
    }
    if (p_section.items.size() == 3U)
    {
        predicate.rules.push_back(
            { typedList(item.items, 1U), formulaOf(p_section.items[2]) });
    }
}

// ----------------------------------------------------------------------------
//! Reads @c (:action ...) or @c (:durative-action ...).
static ActionSchema readAction(Node const& p_section)
{
    ActionSchema action;
    action.name = p_section.items[1].text;
    action.durative = headOf(p_section) == ":durative-action";
    if (Node const* parameters = keyed(p_section, ":parameters"))
    {
        action.parameters = typedList(parameters->items, 0U);
    }
    if (Node const* effect = keyed(p_section, ":effect"))
    {
        collectEffects(*effect, action);
        collectAtoms(*effect, action, true, When::Untimed);
    }
    for (std::string_view const key : { ":precondition", ":condition" })
    {
        if (Node const* condition = keyed(p_section, key))
        {
            collectAtoms(*condition, action, false, When::Untimed);
            collectPreconditions(*condition, action);
        }
    }
    return action;
}

// ----------------------------------------------------------------------------
Result<DomainSchema> parseDomain(std::string_view p_text)
{
    ROBOTIK_TRY_LET(root,
                    within("PDDL", parseSExpression(lowerCase(p_text), true)));
    if (headOf(root) != "define" || root.items.size() < 2U ||
        headOf(root.items[1]) != "domain" || root.items[1].items.size() != 2U)
    {
        return failure("PDDL: a domain starts with (define (domain <name>)");
    }
    DomainSchema schema;
    schema.name = root.items[1].items[1].text;
    for (Node const& section : root.items)
    {
        std::string_view const head = headOf(section);
        if (head == ":types" || head == ":constants")
        {
            auto& names = head == ":types" ? schema.types : schema.constants;
            for (Parameter const& item : typedList(section.items, 1U))
            {
                names[item.name] = item.type;
            }
        }
        else if (head == ":predicates")
        {
            for (Node const& item : section.items)
            {
                if (std::string const name(headOf(item)); !name.empty())
                {
                    PredicateSchema& predicate = schema.predicates[name];
                    predicate.name = name;
                    predicate.comment = lineComment(p_text, item.begin);
                    predicate.types = typesOf(item);
                }
            }
        }
        else if (head == ":derived" && section.items.size() >= 2U)
        {
            readRule(section, schema);
        }
        else if ((head == ":action" || head == ":durative-action") &&
                 section.items.size() >= 2U)
        {
            ActionSchema action = readAction(section);
            schema.actions[action.name] = std::move(action);
        }
    }
    return schema;
}

} // namespace robotik
