// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"
#include "WorldFacts.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Planning/InferenceEngine.hpp"
#include "runtime/Common/SExpression.hpp"
#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! Questions asked together, about the same beliefs, with what was computed
//! for them: an atom read by several rules is computed once.
// ****************************************************************************
struct Knowledge::Evaluation
{
    //! No rule came back to an open atom.
    static constexpr std::size_t NO_LOOP =
        std::numeric_limits<std::size_t>::max();

    CellContext const& context; //!< Beliefs and time.
    //! Atoms being computed: a rule that comes back to one of them adds
    //! nothing by this way (near a b, because near b a, because near a b).
    std::vector<Atom> open{};
    //! Lowest place in @ref open a rule came back to: the values computed
    //! above it are true only inside this loop, they are not kept.
    std::size_t loop = NO_LOOP;
    std::map<Atom, Truth> known{};         //!< Atoms computed.
    std::optional<std::set<Atom>> facts{}; //!< @ref getFacts, sorted.
    bool given = false; //!< The rules of the file have the facts.
};

// -----------------------------------------------------------------------------
static Truth negation(Truth p_value)
{
    return p_value == Truth::Unknown ? Truth::Unknown
                                     : truth(p_value == Truth::False);
}

// -----------------------------------------------------------------------------
//! One step of "every" (@p p_all) or of "one at least".
//! @param p_result Value of the parts so far, changed.
//! @return True when the parts left cannot change the result.
static bool combine(bool p_all, Truth p_part, Truth& p_result)
{
    Truth const decisive = truth(!p_all);
    if (p_part == decisive)
    {
        p_result = decisive;
        return true;
    }
    if (p_part == Truth::Unknown)
    {
        p_result = Truth::Unknown;
    }
    return false;
}

// ****************************************************************************
//! An engine with its rules, and the last answers: the rules are computed
//! again only when a fact changed.
// ****************************************************************************
class Knowledge::RuleBook
{
public:

    // -------------------------------------------------------------------------
    //! @param p_engine The engine, its rules read.
    // -------------------------------------------------------------------------
    explicit RuleBook(std::unique_ptr<InferenceEngine> p_engine)
        : defined(p_engine->getDefined()), m_engine(std::move(p_engine))
    {
    }

    // -------------------------------------------------------------------------
    //! @return True when the rules define this predicate.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool defines(std::string_view p_predicate) const
    {
        return std::ranges::find(defined, p_predicate, &PredicateName::name) !=
               defined.end();
    }

    // -------------------------------------------------------------------------
    //! Gives what the robot believes now, in a stable order; the same facts
    //! again cost one comparison.
    // -------------------------------------------------------------------------
    void give(std::vector<ObservedAtom> p_facts)
    {
        if (m_facts && *m_facts == p_facts)
        {
            return;
        }
        m_answers.clear();
        m_facts = std::move(p_facts);
        if (Result<void> const given = m_engine->setFacts(*m_facts); !given)
        {
            error = given.error();
            m_facts.reset();
        }
    }

    // -------------------------------------------------------------------------
    //! @return The value of an atom for the facts of @ref give; unknown when
    //!   the engine fails.
    // -------------------------------------------------------------------------
    [[nodiscard]] Truth ask(Atom const& p_atom)
    {
        if (!m_facts)
        {
            return Truth::Unknown;
        }
        auto known = m_answers.find(p_atom.predicate);
        if (known == m_answers.end())
        {
            Result<std::vector<ObservedAtom>> const solved =
                m_engine->solve({ p_atom.predicate, p_atom.args.size() });
            if (!solved)
            {
                error = solved.error();
                return Truth::Unknown;
            }
            std::map<Atom, Truth> values;
            for (auto const& [atom, value] : solved.value())
            {
                // Proved twice: true once is enough.
                Truth& kept = values.try_emplace(atom, value).first->second;
                kept = value == Truth::True ? value : kept;
            }
            known =
                m_answers.emplace(p_atom.predicate, std::move(values)).first;
        }
        auto const answer = known->second.find(p_atom);
        return answer == known->second.end() ? Truth::False : answer->second;
    }

    std::vector<PredicateName> const defined; //!< Predicates of the rules.
    std::string error; //!< Last failure of the engine, or empty.

private:

    std::unique_ptr<InferenceEngine> m_engine;        //!< Computes.
    std::optional<std::vector<ObservedAtom>> m_facts; //!< Given last.
    //! Answers for @ref m_facts, by predicate.
    std::map<std::string, std::map<Atom, Truth>, std::less<>> m_answers;
};

// -----------------------------------------------------------------------------
//! The names of the objects as the PDDL problem writes them.
static Atom inLowerCase(Atom p_atom)
{
    std::ranges::transform(p_atom.args, p_atom.args.begin(), lowerCase);
    return p_atom;
}

// -----------------------------------------------------------------------------
Knowledge::Knowledge(KnowledgeSpec const& p_spec,
                     std::span<PlanningEntity const> p_entities,
                     PlanningDomain const& p_domain)
    : m_domain(p_domain), m_file(p_spec.domain)
{
    std::ifstream in(m_file);
    if (!in)
    {
        throw std::runtime_error("cannot read the PDDL domain " +
                                 m_file.string());
    }
    std::ostringstream text;
    text << in.rdbuf();
    m_text = text.str();
    Result<DomainSchema> schema = parseDomain(m_text);
    if (!schema)
    {
        throw std::runtime_error(m_file.string() + ": " + schema.error());
    }
    m_schema = schema.take();

    std::vector<std::string> errors;
    addActions(errors);
    checkWords(errors);
    readWorld(p_entities, errors);
    if (!p_spec.rules.empty())
    {
        if (Result<void> const read = readRules(p_spec.rules); !read)
        {
            errors.push_back(read.error());
        }
    }
    for (Literal const& fact : p_spec.facts)
    {
        std::string const where = "facts: " + toString(fact) + ": ";
        if (Result<void> const fits = check(fact); !fits)
        {
            errors.push_back(where + fits.error());
        }
        if (!fact.positive)
        {
            errors.push_back(
                where + "facts are true atoms (what is not listed is false)");
        }
        m_facts.push_back({ inLowerCase(fact.atom), fact.positive });
    }
    readWorldFacts(p_entities);
    checkLooks(errors);
    checkSources(errors);
    if (!errors.empty())
    {
        std::string all = m_file.filename().string() + ": " +
                          std::to_string(errors.size()) + " problem(s):";
        for (std::string const& error : errors)
        {
            all += "\n  - " + error;
        }
        throw std::runtime_error(all);
    }
}

// -----------------------------------------------------------------------------
void Knowledge::checkWords(std::vector<std::string>& p_errors) const
{
    auto const written =
        [](std::string const& p_name, std::vector<std::string> const& p_types)
    { return toPddl(Atom{ p_name, p_types }); };
    for (ExpectedPredicate const& word : m_domain.getExpected())
    {
        std::string const name = lowerCase(word.name);
        auto const found = m_schema.predicates.find(name);
        if (found == m_schema.predicates.end())
        {
            std::vector<std::string_view> known;
            for (auto const& [predicate, schema] : m_schema.predicates)
            {
                known.push_back(predicate);
            }
            std::string const close = closestWord(name, known);
            p_errors.push_back(
                "C++ names the predicate " + written(name, word.types) +
                ", and this domain does not have it" +
                (close.empty() ? "" : ": did you mean '" + close + "'?"));
            continue;
        }
        if (found->second.types != word.types)
        {
            p_errors.push_back("C++ says " + written(name, word.types) +
                               " with these types, and this domain " +
                               written(name, found->second.types));
        }
        for (auto const& [type, parent] : word.parents)
        {
            if (!isA(m_schema, type, parent))
            {
                p_errors.push_back("C++ says that a " + type + " is a " +
                                   parent + ", and this domain does not");
            }
        }
    }
}

// -----------------------------------------------------------------------------
void Knowledge::checkLooks(std::vector<std::string>& p_errors) const
{
    for (LookRule const& rule : m_domain.getLooks())
    {
        std::string const where = "look '" + rule.predicate + "': ";
        auto const predicate = m_schema.predicates.find(rule.predicate);
        if (predicate == m_schema.predicates.end())
        {
            p_errors.push_back(where + "unknown predicate");
            continue;
        }

        // A look has no real object here: names that cannot exist (?a0, ?a1)
        // take their places in the goal.
        std::vector<std::string> const& types = predicate->second.types;
        std::vector<std::string> args;
        for (std::size_t i = 0U; i < types.size(); ++i)
        {
            args.push_back("?a" + std::to_string(i));
        }
        std::string text;
        try
        {
            text = expand(rule.goal, args);
        }
        catch (std::out_of_range const& error)
        {
            p_errors.push_back(where + error.what());
            continue;
        }

        // The goal of the look must be one the planner accepts.
        Result<Goal> const goal = parseGoal(text);
        if (!goal || !goal.value().now.empty())
        {
            p_errors.push_back(
                where + (goal ? "a goal without (now ...)" : goal.error()));
            continue;
        }
        for (Literal const& literal : goal.value().literals)
        {
            if (Result<void> const fits = check(literal); !fits)
            {
                p_errors.push_back(where + toString(literal) + ": " +
                                   fits.error());
                continue;
            }

            // The type of each place must fit the predicate that receives it.
            std::vector<std::string> const& wanted =
                m_schema.predicates.at(literal.atom.predicate).types;
            for (std::size_t i = 0U; i < wanted.size(); ++i)
            {
                auto const from = std::ranges::find(args, literal.atom.args[i]);
                if (from == args.end())
                {
                    continue;
                }
                auto const n = static_cast<std::size_t>(from - args.begin());
                if (!isA(m_schema, types[n], wanted[i]))
                {
                    p_errors.push_back(where + "{" + std::to_string(n) +
                                       "} is a " + types[n] + ", not a " +
                                       wanted[i]);
                }
            }
        }
    }
}

// -----------------------------------------------------------------------------
void Knowledge::addActions(std::vector<std::string>& p_errors)
{
    std::string added;
    for (auto const& [name, text] : m_domain.getActions())
    {
        if (m_schema.actions.contains(name))
        {
            p_errors.push_back("action '" + name +
                               "' is in this file and in the scenario logic "
                               "(PlanningDomain::action): keep one");
        }
        added += "\n  " + text;
    }
    if (added.empty() || !p_errors.empty())
    {
        return;
    }
    // Before the last parenthesis of the domain, not one of a comment.
    SExpression const domain =
        robotik::require(parseSExpression(lowerCase(m_text), true));
    m_text.insert(domain.end - 1U, added + "\n");
    m_schema = robotik::require(parseDomain(m_text));
}

// -----------------------------------------------------------------------------
Knowledge::~Knowledge() = default;

// -----------------------------------------------------------------------------
void Knowledge::readWorld(std::span<PlanningEntity const> p_entities,
                          std::vector<std::string>& p_errors)
{
    for (PlanningEntity const& entity : p_entities)
    {
        if (entity.kind.empty())
        {
            continue;
        }
        std::string const where = "entity '" + entity.id + "': ";
        PlanningObject object{ entity.id, lowerCase(entity.id), entity.kind };
        if (!isPddlName(object.name))
        {
            p_errors.push_back(
                where +
                "its id is not a PDDL name (letters, digits, '_', '-')");
        }
        if (m_schema.constants.contains(object.name) ||
            !m_ids.emplace(object.name, object.id).second)
        {
            p_errors.push_back(where + "same PDDL name as another entity or "
                                       "constant (case is ignored)");
        }
        if (object.type != "object" && !m_schema.types.contains(object.type))
        {
            p_errors.push_back(where + "kind '" + object.type +
                               "' is not a type of the domain");
        }
        m_objects.push_back(std::move(object));
    }
    if (m_objects.empty() && m_schema.constants.empty())
    {
        p_errors.push_back(
            "no world entity has a kind: the problem has no object");
    }
    // Neither the objects nor the types change: the names are sorted once.
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        for (std::string const& type : predicate.types)
        {
            m_names.try_emplace(type, findNames(type));
        }
    }
    for (auto const& [type, parent] : m_schema.types)
    {
        m_names.try_emplace(type, findNames(type));
        m_names.try_emplace(parent, findNames(parent));
    }
    m_names.try_emplace("object", findNames("object"));
}

// -----------------------------------------------------------------------------
Result<void>
Knowledge::readRules(std::vector<std::filesystem::path> const& p_files)
{
    // What a rule may read: what the robot sees, what it was told and the
    // facts. Not what other rules compute.
    std::vector<PredicateName> given{ { "kind", 2U }, { "is_a", 2U } };
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        if (name == "kind" || name == "is_a")
        {
            return failure("rules: the domain has a predicate '" + name +
                           "': this name is the type of an object in the "
                           "rules, rename the predicate");
        }
        if (m_domain.observer(name) != nullptr ||
            (!predicate.derived && m_domain.findDerivation(name) == nullptr))
        {
            given.push_back({ name, predicate.types.size() });
        }
    }
    ROBOTIK_TRY_LET(engine, openRules(p_files, given));
    m_rules = std::make_unique<RuleBook>(std::move(engine));
    bool useful = false;
    for (PredicateName const& rule : m_rules->defined)
    {
        auto const predicate = m_schema.predicates.find(rule.name);
        if (predicate == m_schema.predicates.end())
        {
            continue; // A step of the rules, internal to the file.
        }
        useful = true;
        if (predicate->second.types.size() != rule.arity)
        {
            return failure("rules: " + rule.name + "/" +
                           std::to_string(rule.arity) +
                           ": the predicate of the domain has " +
                           std::to_string(predicate->second.types.size()) +
                           " argument(s)");
        }
        if (m_domain.observer(rule.name) != nullptr)
        {
            return failure("rules: '" + rule.name +
                           "' has an observer in the scenario logic: the "
                           "robot sees it, a rule cannot say otherwise");
        }
    }
    return useful ? success()
                  : failure("rules: no rule defines a predicate of the domain");
}

// -----------------------------------------------------------------------------
void Knowledge::readWorldFacts(std::span<PlanningEntity const> p_entities)
{
    // Anything else that gives the predicate wins: a robot that sees the colors
    // has an observer, a scenario may write its own facts, an action may paint.
    auto const isGiven = [this](std::string const& p_name)
    {
        return m_domain.observer(p_name) != nullptr || isOpaque(p_name) ||
               m_schema.predicates.at(p_name).derived ||
               std::ranges::any_of(
                   m_facts,
                   [&p_name](Literal const& p_fact)
                   { return p_fact.atom.predicate == p_name; }) ||
               std::ranges::any_of(m_domain.getAsked(),
                                   [&p_name](AskRule const& p_rule)
                                   { return p_rule.predicate == p_name; }) ||
               std::ranges::any_of(
                   m_schema.actions,
                   [&p_name](auto const& p_action)
                   {
                       auto const changes = [&p_name](auto const& p_end)
                       {
                           return std::ranges::any_of(
                               p_end.writes,
                               [&p_name](Atom const& p_atom)
                               { return p_atom.predicate == p_name; });
                       };
                       return changes(p_action.second.start) ||
                              changes(p_action.second.end);
                   });
    };
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        if (WorldFacts::isWord(name, predicate.types.size()) && !isGiven(name))
        {
            m_from_world.insert(name);
        }
    }
    m_world = std::make_unique<WorldFacts>(p_entities);
}

// -----------------------------------------------------------------------------
bool Knowledge::isFromWorld(std::string_view p_predicate) const
{
    return m_from_world.contains(p_predicate);
}

// -----------------------------------------------------------------------------
void Knowledge::checkSources(std::vector<std::string>& p_errors) const
{
    // What a person may tell is false until they tell it: no fact needed.
    std::set<std::string, std::less<>> given;
    for (Literal const& fact : m_facts)
    {
        given.insert(fact.atom.predicate);
    }
    for (AskRule const& rule : m_domain.getAsked())
    {
        given.insert(rule.predicate);
    }
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        bool const computed = isOpaque(name);
        if (predicate.derived && computed)
        {
            p_errors.push_back("predicate '" + name +
                               "' has a :derived rule in the domain and "
                               "another one in C++ or in a file of rules: "
                               "keep one");
        }
        if (!predicate.derived && !computed && !isFromWorld(name) &&
            m_domain.observer(name) == nullptr && !given.contains(name))
        {
            p_errors.push_back("predicate '" + name +
                               "' has no observer (PlanningDomain::observe in "
                               "the scenario logic) and no fact (facts:)");
        }
    }
    for (auto const& [name, observer] : m_domain.observers())
    {
        if (!m_schema.predicates.contains(name))
        {
            p_errors.push_back("observer '" + name +
                               "' is not a predicate of the domain");
        }
    }
    for (auto const& [name, derivation] : m_domain.getDerivations())
    {
        if (!m_schema.predicates.contains(name))
        {
            p_errors.push_back("PlanningDomain::derive('" + name +
                               "') is not a predicate of the domain");
        }
    }
}

// -----------------------------------------------------------------------------
std::string Knowledge::getRuleError() const
{
    return m_rules ? m_rules->error : std::string{};
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Atom const& p_atom,
                          CellContext const& p_context) const
{
    Evaluation evaluation{ p_context };
    return evaluate(inLowerCase(p_atom), evaluation);
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Literal const& p_literal,
                          CellContext const& p_context) const
{
    Truth const value = evaluate(p_literal.atom, p_context);
    return p_literal.positive ? value : negation(value);
}

// -----------------------------------------------------------------------------
std::vector<Truth> Knowledge::evaluate(std::span<Literal const> p_literals,
                                       CellContext const& p_context) const
{
    Evaluation evaluation{ p_context };
    std::vector<Truth> values;
    values.reserve(p_literals.size());
    for (Literal const& literal : p_literals)
    {
        Truth const value = evaluate(inLowerCase(literal.atom), evaluation);
        values.push_back(literal.positive ? value : negation(value));
    }
    return values;
}

// -----------------------------------------------------------------------------
//! Replaces the variables of an atom by their objects.
template <class Bindings>
static Atom ground(Atom p_atom, Bindings const& p_bindings)
{
    for (std::string& arg : p_atom.args)
    {
        if (auto const value = p_bindings.find(arg); value != p_bindings.end())
        {
            arg = value->second;
        }
    }
    return p_atom;
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Goal const& p_goal,
                          CellContext const& p_context) const
{
    Evaluation evaluation{ p_context };
    return evaluate(p_goal, {}, evaluation);
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Goal const& p_goal,
                          Bindings p_chosen,
                          Evaluation& p_evaluation) const
{
    Truth result = Truth::False;
    forEachChoice(p_goal,
                  std::move(p_chosen),
                  p_evaluation,
                  [&result](Bindings const&, Truth p_value)
                  {
                      result = p_value;
                      return p_value != Truth::True;
                  });
    return result;
}

// -----------------------------------------------------------------------------
std::vector<Match> Knowledge::query(Goal const& p_goal,
                                    CellContext const& p_context) const
{
    std::vector<Match> found;
    Evaluation evaluation{ p_context };
    forEachChoice(p_goal,
                  {},
                  evaluation,
                  [&](Bindings const& p_bindings, Truth p_value)
                  {
                      Match& match = found.emplace_back();
                      match.value = p_value;
                      for (auto const& [variable, name] : p_bindings)
                      {
                          match.objects[variable.substr(1U)] = idOf(name);
                      }
                      return true;
                  });
    return found;
}

// -----------------------------------------------------------------------------
std::vector<Match> Knowledge::findDescribed(Goal const& p_goal,
                                            Parameter const& p_variable,
                                            CellContext const& p_context) const
{
    Goal description = getDescription(p_goal);
    std::erase_if(description.variables,
                  [&p_variable](Parameter const& p_other)
                  { return p_other.name == p_variable.name; });
    std::vector<Match> found;
    Evaluation evaluation{ p_context };
    for (std::string const& name : getNames(p_variable.type))
    {
        // One way to be true is enough: the others say nothing more of it.
        Truth const value = evaluate(
            description, { { "?" + p_variable.name, name } }, evaluation);
        if (value != Truth::False)
        {
            found.push_back({ { { p_variable.name, idOf(name) } }, value });
        }
    }
    return found;
}

// -----------------------------------------------------------------------------
std::vector<Atom> Knowledge::findUnknown(Goal const& p_goal,
                                         CellContext const& p_context) const
{
    std::vector<Atom> found;
    std::set<Atom> seen;
    Evaluation evaluation{ p_context };
    forEachChoice(
        p_goal,
        {},
        evaluation,
        [&](Bindings const& p_bindings, Truth p_value)
        {
            if (p_value != Truth::Unknown)
            {
                return true;
            }
            for (std::vector<Literal> const* const literals :
                 { &p_goal.now, &p_goal.literals })
            {
                for (Literal const& literal : *literals)
                {
                    Atom atom = ground(inLowerCase(literal.atom), p_bindings);
                    if (evaluate(atom, evaluation) == Truth::Unknown &&
                        seen.insert(atom).second)
                    {
                        atom.args = ids(atom.args);
                        found.push_back(std::move(atom));
                    }
                }
            }
            return true;
        });
    return found;
}

// -----------------------------------------------------------------------------
Truth Knowledge::see(Observer const& p_observer,
                     Atom const& p_atom,
                     CellContext const& p_context) const
{
    std::vector<std::string> const args = ids(p_atom.args);
    // A belief too old says nothing any more.
    for (std::string const& id : args)
    {
        WorldObject const* belief = p_context.beliefs.find(id);
        if (belief != nullptr && observed(*belief) &&
            p_context.time - belief->seen > m_max_age)
        {
            return Truth::Unknown;
        }
    }
    return p_observer(p_context, args);
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Atom const& p_atom, Evaluation& p_evaluation) const
{
    if (auto const known = p_evaluation.known.find(p_atom);
        known != p_evaluation.known.end())
    {
        return known->second;
    }
    CellContext const& context = p_evaluation.context;
    auto keep = [&](Truth p_value)
    { return p_evaluation.known.emplace(p_atom, p_value).first->second; };
    if (isFromWorld(p_atom.predicate))
    {
        return keep(m_world->read(p_atom));
    }
    if (Observer const* observer = m_domain.observer(p_atom.predicate))
    {
        return keep(see(*observer, p_atom, context));
    }
    auto const found = m_schema.predicates.find(p_atom.predicate);
    if (found == m_schema.predicates.end())
    {
        return Truth::Unknown;
    }
    Derivation const* const derivation =
        m_domain.findDerivation(p_atom.predicate);
    PredicateSchema const& predicate = found->second;
    if (derivation == nullptr && m_rules && m_rules->defines(p_atom.predicate))
    {
        return keep(infer(p_atom, p_evaluation));
    }
    if (derivation == nullptr && !predicate.derived)
    {
        // No sensor gives it: true when told by a person, or in the facts.
        if (!p_evaluation.facts)
        {
            std::vector<Atom> facts = getFacts(context.beliefs);
            p_evaluation.facts.emplace(facts.begin(), facts.end());
        }
        return truth(p_evaluation.facts->contains(p_atom));
    }

    if (auto const again = std::ranges::find(p_evaluation.open, p_atom);
        again != p_evaluation.open.end())
    {
        p_evaluation.loop = std::min(
            p_evaluation.loop,
            static_cast<std::size_t>(again - p_evaluation.open.begin()));
        return Truth::False;
    }
    std::size_t const place = p_evaluation.open.size();
    p_evaluation.open.push_back(p_atom);
    Truth result = Truth::False;
    if (derivation != nullptr)
    {
        Facts const facts(
            context,
            [this, &p_evaluation](std::string_view p_predicate,
                                  std::vector<std::string> p_args)
            {
                std::ranges::transform(p_args, p_args.begin(), lowerCase);
                return evaluate(
                    Atom{ std::string(p_predicate), std::move(p_args) },
                    p_evaluation);
            },
            [this](std::string_view p_type) { return ids(getNames(p_type)); });
        result = (*derivation)(facts, ids(p_atom.args));
    }
    else
    {
        for (DerivedRule const& rule : predicate.rules)
        {
            Bindings bindings;
            for (std::size_t i = 0U; i < rule.parameters.size(); ++i)
            {
                bindings["?" + rule.parameters[i].name] =
                    i < p_atom.args.size() ? p_atom.args[i] : std::string{};
            }
            if (combine(
                    false, evaluate(rule.body, bindings, p_evaluation), result))
            {
                break;
            }
        }
    }
    p_evaluation.open.pop_back();
    if (p_evaluation.loop < place)
    {
        return result; // Its value depends on an atom not computed yet.
    }
    p_evaluation.loop = Evaluation::NO_LOOP;
    return keep(result);
}

// -----------------------------------------------------------------------------
struct Knowledge::Search
{
    std::vector<Parameter> const& variables;
    //! The literals to read once this number of variables has an object.
    std::vector<std::vector<Literal>> literals;
    Evaluation& evaluation;
    std::function<bool(Bindings const&, Truth)> const& visit;
    Bindings bindings{};
};

// -----------------------------------------------------------------------------
bool Knowledge::search(Search& p_search,
                       std::size_t p_index,
                       Truth p_value) const
{
    for (Literal const& literal : p_search.literals[p_index])
    {
        Truth const atom = evaluate(ground(literal.atom, p_search.bindings),
                                    p_search.evaluation);
        Truth const value = literal.positive ? atom : negation(atom);
        if (value == Truth::False)
        {
            return true; // Another object may fit.
        }
        p_value = value == Truth::Unknown ? value : p_value;
    }
    if (p_index == p_search.variables.size())
    {
        return p_search.visit(p_search.bindings, p_value);
    }
    Parameter const& variable = p_search.variables[p_index];
    for (std::string const& name : getNames(variable.type))
    {
        p_search.bindings["?" + variable.name] = name;
        if (!search(p_search, p_index + 1U, p_value))
        {
            return false;
        }
    }
    p_search.bindings.erase("?" + variable.name);
    return true;
}

// -----------------------------------------------------------------------------
void Knowledge::forEachChoice(
    Goal const& p_goal,
    Bindings p_chosen,
    Evaluation& p_evaluation,
    std::function<bool(Bindings const&, Truth)> p_visit) const
{
    std::vector<Parameter> const& variables = p_goal.variables;
    std::vector<std::vector<Literal>> steps(variables.size() + 1U);
    for (std::vector<Literal> const* const literals :
         { &p_goal.now, &p_goal.literals })
    {
        for (Literal const& literal : *literals)
        {
            Atom atom = inLowerCase(literal.atom);
            std::size_t step = 0U;
            for (std::size_t i = 0U; i < variables.size(); ++i)
            {
                bool const named =
                    std::ranges::find(atom.args, "?" + variables[i].name) !=
                    atom.args.end();
                step = named ? i + 1U : step;
            }
            steps[step].push_back({ std::move(atom), literal.positive });
        }
    }
    Search all{
        variables, std::move(steps), p_evaluation, p_visit, std::move(p_chosen)
    };
    (void)search(all, 0U, Truth::True);
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Formula const& p_formula,
                          Bindings& p_bindings,
                          Evaluation& p_evaluation) const
{
    using Kind = Formula::Kind;
    switch (p_formula.kind)
    {
        case Kind::Atom:
            return evaluate(ground(p_formula.atom, p_bindings), p_evaluation);
        case Kind::Equal:
        {
            Atom const pair = ground(p_formula.atom, p_bindings);
            return truth(pair.args[0] == pair.args[1]);
        }
        case Kind::Not:
            return negation(
                evaluate(p_formula.parts[0], p_bindings, p_evaluation));
        case Kind::And:
        case Kind::Or:
        {
            bool const all = p_formula.kind == Kind::And;
            Truth result = truth(all);
            for (Formula const& part : p_formula.parts)
            {
                if (combine(
                        all, evaluate(part, p_bindings, p_evaluation), result))
                {
                    break;
                }
            }
            return result;
        }
        case Kind::Imply:
        {
            Truth result = Truth::False;
            if (!combine(false,
                         negation(evaluate(
                             p_formula.parts[0], p_bindings, p_evaluation)),
                         result))
            {
                (void)combine(
                    false,
                    evaluate(p_formula.parts[1], p_bindings, p_evaluation),
                    result);
            }
            return result;
        }
        case Kind::Exists:
        case Kind::Forall:
            return quantify(p_formula, 0U, p_bindings, p_evaluation);
        case Kind::Other:
            return Truth::Unknown;
    }
    return Truth::Unknown;
}

// -----------------------------------------------------------------------------
Truth Knowledge::quantify(Formula const& p_formula,
                          std::size_t p_index,
                          Bindings& p_bindings,
                          Evaluation& p_evaluation) const
{
    if (p_index == p_formula.variables.size())
    {
        return evaluate(p_formula.parts[0], p_bindings, p_evaluation);
    }
    bool const all = p_formula.kind == Formula::Kind::Forall;
    Parameter const& variable = p_formula.variables[p_index];
    std::string const key = "?" + variable.name;
    // A variable of the same name outside comes back after this one.
    auto const outside = p_bindings.find(key);
    std::optional<std::string> const saved =
        outside == p_bindings.end() ? std::nullopt
                                    : std::optional(outside->second);
    Truth result = truth(all);
    for (std::string const& name : getNames(variable.type))
    {
        p_bindings[key] = name;
        if (combine(all,
                    quantify(p_formula, p_index + 1U, p_bindings, p_evaluation),
                    result))
        {
            break;
        }
    }
    if (saved)
    {
        p_bindings[key] = *saved;
    }
    else
    {
        p_bindings.erase(key);
    }
    return result;
}

// -----------------------------------------------------------------------------
Truth Knowledge::infer(Atom const& p_atom, Evaluation& p_evaluation) const
{
    if (!p_evaluation.given)
    {
        m_rules->give(getGiven(p_evaluation.context));
        p_evaluation.given = true;
    }
    return m_rules->ask(p_atom);
}

// -----------------------------------------------------------------------------
std::vector<ObservedAtom>
Knowledge::getGiven(CellContext const& p_context) const
{
    std::vector<ObservedAtom> facts;
    // What the robot sees, then what the world file says of its objects.
    std::vector<std::pair<std::string, Observer const*>> sources;
    for (auto const& [name, observer] : m_domain.observers())
    {
        sources.emplace_back(name, &observer);
    }
    for (std::string const& name : m_from_world)
    {
        sources.emplace_back(name, nullptr);
    }
    for (auto const& [name, observer] : sources)
    {
        auto const predicate = m_schema.predicates.find(name);
        if (predicate == m_schema.predicates.end())
        {
            continue;
        }
        Atom const any{
            name, std::vector<std::string>(predicate->second.types.size(), "?")
        };
        forEachAtom(any,
                    predicate->second.types,
                    [&](Atom const& p_found)
                    {
                        if (Truth const value =
                                observer == nullptr
                                    ? m_world->read(p_found)
                                    : see(*observer, p_found, p_context);
                            value != Truth::False)
                        {
                            facts.emplace_back(p_found, value);
                        }
                    });
    }
    for (Atom& fact : getFacts(p_context.beliefs))
    {
        facts.emplace_back(std::move(fact), Truth::True);
    }
    // What does not change: the kind of each object, and the kinds above it.
    auto describe = [&](std::string const& p_name, std::string const& p_type)
    {
        facts.emplace_back(Atom{ "kind", { p_name, p_type } }, Truth::True);
        facts.emplace_back(Atom{ "is_a", { p_name, p_type } }, Truth::True);
        // The bound stops a cycle in a malformed hierarchy.
        std::string type = p_type;
        for (std::size_t depth = 0U; depth <= m_schema.types.size(); ++depth)
        {
            auto const parent = m_schema.types.find(type);
            if (parent == m_schema.types.end() || parent->second == type)
            {
                break;
            }
            type = parent->second;
            facts.emplace_back(Atom{ "is_a", { p_name, type } }, Truth::True);
        }
    };
    for (PlanningObject const& object : m_objects)
    {
        describe(object.name, object.type);
    }
    for (auto const& [constant, type] : m_schema.constants)
    {
        describe(constant, type);
    }
    return facts;
}

// -----------------------------------------------------------------------------
void Knowledge::forEachAtom(
    Atom const& p_pattern,
    std::vector<std::string> const& p_types,
    std::function<void(Atom const&)> const& p_visit) const
{
    std::vector<std::vector<std::string>> candidates;
    for (std::size_t i = 0U; i < p_types.size(); ++i)
    {
        std::string const& arg = p_pattern.args[i];
        candidates.push_back(arg.starts_with('?')
                                 ? getNames(p_types[i])
                                 : std::vector<std::string>{ arg });
    }
    Atom atom = p_pattern;
    std::function<void(std::size_t)> visit = [&](std::size_t p_index)
    {
        if (p_index == candidates.size())
        {
            p_visit(atom);
            return;
        }
        for (std::string const& candidate : candidates[p_index])
        {
            // The same variable twice is the same object: (next_to ?a ?a).
            bool fits = true;
            for (std::size_t k = 0U; k < p_index; ++k)
            {
                bool const same = p_pattern.args[p_index].size() > 1U &&
                                  p_pattern.args[k] == p_pattern.args[p_index];
                fits = fits && (!same || atom.args[k] == candidate);
            }
            if (fits)
            {
                atom.args[p_index] = candidate;
                visit(p_index + 1U);
            }
        }
    };
    visit(0U);
}

// -----------------------------------------------------------------------------
std::vector<ObservedAtom> Knowledge::query(Literal const& p_pattern,
                                           CellContext const& p_context) const
{
    std::vector<ObservedAtom> result;
    if (!check(p_pattern))
    {
        return result;
    }
    Evaluation evaluation{ p_context };
    forEachAtom(inLowerCase(p_pattern.atom),
                m_schema.predicates.at(p_pattern.atom.predicate).types,
                [&](Atom const& p_atom)
                {
                    Truth value = evaluate(p_atom, evaluation);
                    value = p_pattern.positive ? value : negation(value);
                    if (value != Truth::False)
                    {
                        result.emplace_back(p_atom, value);
                    }
                });
    return result;
}

// -----------------------------------------------------------------------------
std::vector<ObservedAtom> Knowledge::observe(CellContext const& p_context) const
{
    std::vector<ObservedAtom> result;
    Evaluation evaluation{ p_context };
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        if (m_domain.observer(name) == nullptr && !isOpaque(name) &&
            !isFromWorld(name))
        {
            continue;
        }
        Atom const any{ name,
                        std::vector<std::string>(predicate.types.size(), "?") };
        forEachAtom(
            any,
            predicate.types,
            [&](Atom const& p_atom)
            { result.emplace_back(p_atom, evaluate(p_atom, evaluation)); });
    }
    return result;
}

// -----------------------------------------------------------------------------
std::vector<Atom> Knowledge::getFacts(Beliefs const& p_beliefs) const
{
    std::vector<Atom> facts;
    std::vector<ToldFact> told;
    for (ToldFact fact : p_beliefs.getTold())
    {
        // A predicate the robot observes is not taken from words; one the
        // domain does not know is about something else.
        auto const predicate = m_schema.predicates.find(fact.predicate);
        if (predicate == m_schema.predicates.end() ||
            predicate->second.derived ||
            predicate->second.types.size() != fact.args.size() ||
            m_domain.observer(fact.predicate) != nullptr ||
            isFromWorld(fact.predicate))
        {
            continue;
        }
        for (std::string& arg : fact.args)
        {
            arg = lowerCase(arg);
        }
        facts.push_back({ fact.predicate, fact.args });
        told.push_back(std::move(fact));
    }
    for (Literal const& fact : m_facts)
    {
        ToldFact const prior{ fact.atom.predicate, fact.atom.args };
        if (std::ranges::none_of(told,
                                 [&prior](ToldFact const& p_told)
                                 { return isAboutTheSame(p_told, prior); }))
        {
            facts.push_back(fact.atom);
        }
    }
    return facts;
}

// -----------------------------------------------------------------------------
Result<void> Knowledge::check(Literal const& p_literal) const
{
    Atom const& atom = p_literal.atom;
    auto const predicate = m_schema.predicates.find(atom.predicate);
    if (predicate == m_schema.predicates.end())
    {
        return failure("unknown predicate");
    }
    std::vector<std::string> const& types = predicate->second.types;
    if (types.size() != atom.args.size())
    {
        return failure("expects " + std::to_string(types.size()) +
                       " argument(s)");
    }
    for (std::size_t i = 0U; i < types.size(); ++i)
    {
        std::string const name = lowerCase(atom.args[i]);
        if (name.starts_with('?'))
        {
            continue;
        }
        std::string const* type = nullptr;
        if (auto const constant = m_schema.constants.find(name);
            constant != m_schema.constants.end())
        {
            type = &constant->second;
        }
        else if (auto const object =
                     std::ranges::find(m_objects, name, &PlanningObject::name);
                 object != m_objects.end())
        {
            type = &object->type;
        }
        if (type == nullptr)
        {
            return failure("'" + name +
                           "' is neither an entity with a kind nor a constant");
        }
        if (!isA(m_schema, *type, types[i]))
        {
            return failure("'" + name + "' is a " + *type + ", not a " +
                           types[i]);
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<Goal> Knowledge::complete(Goal p_goal) const
{
    if (isEmpty(p_goal))
    {
        return failure("no goal");
    }
    std::vector<std::string> errors;
    std::map<std::string, std::string, std::less<>> types;
    for (auto const& [name, type] : p_goal.variables)
    {
        if (type == "object")
        {
            continue;
        }
        std::string& known =
            types.try_emplace("?" + lowerCase(name), type).first->second;
        if (isA(m_schema, type, known))
        {
            known = type;
        }
        else if (!isA(m_schema, known, type))
        {
            errors.push_back("?" + name + " is a " + known + " and a " + type);
        }
    }
    // In the order of the goal: the name of a variable must change nothing.
    std::vector<std::string> used;
    auto const read = [&](Literal& literal)
    {
        if (Result<void> const fits = check(literal); !fits)
        {
            errors.push_back(toString(literal) + ": " + fits.error());
            return;
        }
        // PDDL does not tell case apart: a goal may name an entity by its id.
        literal.atom = inLowerCase(std::move(literal.atom));
        std::vector<std::string> const& wanted =
            m_schema.predicates.at(literal.atom.predicate).types;
        for (std::size_t i = 0U; i < wanted.size(); ++i)
        {
            std::string const& name = literal.atom.args[i];
            if (!name.starts_with('?'))
            {
                continue;
            }
            if (std::ranges::find(used, name) == used.end())
            {
                used.push_back(name);
            }
            std::string& type =
                types.try_emplace(name, wanted[i]).first->second;
            if (isA(m_schema, wanted[i], type))
            {
                type = wanted[i];
            }
            else if (!isA(m_schema, type, wanted[i]))
            {
                errors.push_back(toString(literal) + ": " + name + " is a " +
                                 type + ", not a " + wanted[i]);
            }
        }
    };
    std::ranges::for_each(p_goal.now, read);
    std::ranges::for_each(p_goal.literals, read);
    p_goal.variables.clear();
    for (std::string const& name : used)
    {
        std::string const& type = types.at(name);
        if (findNames(type).empty())
        {
            errors.push_back(name + ": the world has no " + type);
        }
        p_goal.variables.push_back({ name.substr(1U), type });
    }
    return errors.empty() ? Result<Goal>(std::move(p_goal))
                          : failure(joined(errors, "; "));
}

// -----------------------------------------------------------------------------
bool Knowledge::canTell(std::string_view p_predicate) const
{
    auto const predicate = m_schema.predicates.find(p_predicate);
    return m_domain.observer(p_predicate) != nullptr || isOpaque(p_predicate) ||
           isFromWorld(p_predicate) ||
           (predicate != m_schema.predicates.end() &&
            !predicate->second.rules.empty());
}

// -----------------------------------------------------------------------------
bool Knowledge::isOpaque(std::string_view p_predicate) const
{
    return m_domain.observer(p_predicate) == nullptr &&
           (m_domain.findDerivation(p_predicate) != nullptr ||
            (m_rules && m_rules->defines(p_predicate) &&
             m_schema.predicates.contains(p_predicate)));
}

// -----------------------------------------------------------------------------
std::string const& Knowledge::idOf(std::string const& p_name) const
{
    auto const id = m_ids.find(p_name);
    return id == m_ids.end() ? p_name : id->second;
}

// -----------------------------------------------------------------------------
std::vector<std::string>
Knowledge::ids(std::vector<std::string> const& p_names) const
{
    std::vector<std::string> result;
    result.reserve(p_names.size());
    for (std::string const& name : p_names)
    {
        auto const id = m_ids.find(lowerCase(name));
        result.push_back(id != m_ids.end() ? id->second : name);
    }
    return result;
}

// -----------------------------------------------------------------------------
std::vector<std::string> const&
Knowledge::getNames(std::string_view p_type) const
{
    static std::vector<std::string> const NONE;
    auto const names = m_names.find(p_type);
    return names == m_names.end() ? NONE : names->second;
}

// -----------------------------------------------------------------------------
std::vector<std::string> Knowledge::findNames(std::string_view p_type) const
{
    std::vector<std::string> names;
    for (PlanningObject const& object : m_objects)
    {
        if (isA(m_schema, object.type, p_type))
        {
            names.push_back(object.name);
        }
    }
    for (auto const& [constant, type] : m_schema.constants)
    {
        if (isA(m_schema, type, p_type))
        {
            names.push_back(constant);
        }
    }
    return names;
}

} // namespace robotik
