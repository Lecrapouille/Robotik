// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/Knowledge.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Context.hpp"

#include <algorithm>
#include <utility>

namespace robotik
{

// ****************************************************************************
//! One question to answer, with what is being computed for it.
// ****************************************************************************
struct Knowledge::Evaluation
{
    CellContext const& context; //!< Beliefs and time.
    //! Atoms being computed: a rule that comes back to one of them adds
    //! nothing by this way (near a b, because near b a, because near a b).
    std::vector<Atom> open{};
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

// -----------------------------------------------------------------------------
RuleBook::RuleBook(std::unique_ptr<InferenceEngine> p_engine)
    : m_engine(std::move(p_engine)), m_defined(m_engine->getDefined())
{
}

// -----------------------------------------------------------------------------
bool RuleBook::defines(std::string_view p_predicate) const
{
    return std::ranges::find(m_defined, p_predicate, &PredicateName::name) !=
           m_defined.end();
}

// -----------------------------------------------------------------------------
Truth RuleBook::ask(std::vector<ObservedAtom> p_facts, Atom const& p_atom)
{
    if (!m_facts || *m_facts != p_facts)
    {
        m_answers.clear();
        m_facts = std::move(p_facts);
        if (Result<void> const given = m_engine->setFacts(*m_facts); !given)
        {
            m_error = given.error();
            m_facts.reset();
            return Truth::Unknown;
        }
    }
    auto known = m_answers.find(p_atom.predicate);
    if (known == m_answers.end())
    {
        Result<std::vector<ObservedAtom>> const solved =
            m_engine->solve({ p_atom.predicate, p_atom.args.size() });
        if (!solved)
        {
            m_error = solved.error();
            return Truth::Unknown;
        }
        std::map<Atom, Truth> values;
        for (auto const& [atom, value] : solved.value())
        {
            // Proved twice: true once is enough.
            Truth& kept = values.try_emplace(atom, value).first->second;
            kept = value == Truth::True ? value : kept;
        }
        known = m_answers.emplace(p_atom.predicate, std::move(values)).first;
    }
    auto const answer = known->second.find(p_atom);
    return answer == known->second.end() ? Truth::False : answer->second;
}

// -----------------------------------------------------------------------------
Knowledge::Knowledge(PlanningDomain const& p_domain,
                     DomainSchema p_schema,
                     std::vector<PlanningObject> p_objects,
                     std::vector<Literal> p_facts,
                     std::shared_ptr<RuleBook> p_rules)
    : m_domain(p_domain),
      m_schema(std::move(p_schema)),
      m_objects(std::move(p_objects)),
      m_facts(std::move(p_facts)),
      m_rules(std::move(p_rules))
{
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Atom const& p_atom,
                          CellContext const& p_context) const
{
    Evaluation evaluation{ p_context };
    return evaluate(p_atom, evaluation);
}

// -----------------------------------------------------------------------------
Truth Knowledge::evaluate(Literal const& p_literal,
                          CellContext const& p_context) const
{
    Truth const value = evaluate(p_literal.atom, p_context);
    return p_literal.positive ? value : negation(value);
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
    CellContext const& context = p_evaluation.context;
    if (Observer const* observer = m_domain.observer(p_atom.predicate))
    {
        return see(*observer, p_atom, context);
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
        return infer(p_atom, context);
    }
    if (derivation == nullptr && !predicate.derived)
    {
        // No sensor gives it: true when told by a person, or in the facts.
        std::vector<Atom> const known = getFacts(context.beliefs);
        return truth(std::ranges::find(known, p_atom) != known.end());
    }

    if (std::ranges::find(p_evaluation.open, p_atom) != p_evaluation.open.end())
    {
        return Truth::False;
    }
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
    return result;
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
Truth Knowledge::infer(Atom const& p_atom, CellContext const& p_context) const
{
    std::vector<ObservedAtom> facts;
    for (auto const& [name, observer] : m_domain.observers())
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
                                see(observer, p_found, p_context);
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
    return m_rules->ask(std::move(facts), p_atom);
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
    forEachAtom(p_pattern.atom,
                m_schema.predicates.at(p_pattern.atom.predicate).types,
                [&](Atom const& p_atom)
                {
                    Truth const value = evaluate(
                        Literal{ p_atom, p_pattern.positive }, p_context);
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
    for (auto const& [name, predicate] : m_schema.predicates)
    {
        if (m_domain.observer(name) == nullptr && !isOpaque(name))
        {
            continue;
        }
        Atom const any{ name,
                        std::vector<std::string>(predicate.types.size(), "?") };
        forEachAtom(
            any,
            predicate.types,
            [&](Atom const& p_atom)
            { result.emplace_back(p_atom, evaluate(p_atom, p_context)); });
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
            m_domain.observer(fact.predicate) != nullptr)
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
        std::string const& name = atom.args[i];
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
bool Knowledge::canTell(std::string_view p_predicate) const
{
    auto const predicate = m_schema.predicates.find(p_predicate);
    return m_domain.observer(p_predicate) != nullptr || isOpaque(p_predicate) ||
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
std::vector<std::string>
Knowledge::ids(std::vector<std::string> const& p_names) const
{
    std::vector<std::string> result;
    result.reserve(p_names.size());
    for (std::string const& name : p_names)
    {
        auto const object =
            std::ranges::find(m_objects, name, &PlanningObject::name);
        result.push_back(object != m_objects.end() ? object->id : name);
    }
    return result;
}

// -----------------------------------------------------------------------------
std::vector<std::string> Knowledge::getNames(std::string_view p_type) const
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
