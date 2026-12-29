// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RoleCheck.hpp"

#include "MethodRunner.hpp"

#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
Literal bind(Literal p_literal, Bindings const& p_bindings)
{
    for (std::string& arg : p_literal.atom.args)
    {
        if (arg.starts_with('?'))
        {
            arg = p_bindings.at(arg.substr(1U));
        }
    }
    return p_literal;
}

// -----------------------------------------------------------------------------
//! The type of each argument of a literal that fits the domain.
static std::vector<std::string> const& typesOf(Knowledge const& p_knowledge,
                                               Literal const& p_literal,
                                               std::string const& p_where)
{
    if (Result<void> const fits = p_knowledge.check(p_literal); !fits)
    {
        throw std::runtime_error(p_where + fits.error());
    }
    return p_knowledge.getSchema()
        .predicates.at(p_literal.atom.predicate)
        .types;
}

// -----------------------------------------------------------------------------
//! Every way to give an object to each variable of a literal.
static std::vector<Bindings> bindingsOf(Knowledge const& p_knowledge,
                                        Literal const& p_literal,
                                        std::vector<std::string> const& p_types)
{
    std::vector<Bindings> all{ {} };
    for (std::size_t i = 0U; i < p_types.size(); ++i)
    {
        std::string const& arg = p_literal.atom.args[i];
        std::string const variable =
            arg.starts_with('?') ? arg.substr(1U) : std::string();
        if (variable.empty() || (!all.empty() && all[0].contains(variable)))
        {
            continue; // An object, or a variable written twice.
        }
        std::vector<Bindings> longer;
        for (Bindings const& given : all)
        {
            for (PlanningObject const& object : p_knowledge.getObjects())
            {
                if (isA(p_knowledge.getSchema(), object.type, p_types[i]))
                {
                    longer.push_back(given);
                    longer.back()[variable] = object.id;
                }
            }
        }
        all = std::move(longer);
    }
    return all;
}

// -----------------------------------------------------------------------------
static void checkServed(RoleSpec const& p_role,
                        Knowledge const& p_knowledge,
                        std::vector<std::string> const& p_offered)
{
    for (Literal const& served : p_role.serve)
    {
        std::string const where = "mission.serve: " + toString(served) + ": ";
        (void)typesOf(p_knowledge, served, where);
        auto const same = [&served](Literal const& p_other) noexcept
        { return p_other.atom.predicate == served.atom.predicate; };
        if (!served.positive)
        {
            throw std::runtime_error(where + "a goal to reach is not negative");
        }
        if (std::ranges::count_if(p_role.serve, same) > 1)
        {
            throw std::runtime_error(where + "a predicate is served once");
        }
        if (std::ranges::find(p_offered, served.atom.predicate) ==
            p_offered.end())
        {
            throw std::runtime_error(where +
                                     "the logic does not offer this goal "
                                     "(PlanningDomain::offer)");
        }
    }
}

// -----------------------------------------------------------------------------
//! A condition of a recipe is on the objects of its goal, of the same kind.
static void checkCondition(Recipe const& p_recipe,
                           Literal const& p_condition,
                           Knowledge const& p_knowledge,
                           std::string const& p_where)
{
    std::vector<std::string> const& wanted =
        typesOf(p_knowledge, p_condition, p_where);
    std::vector<std::string> const& goal = p_recipe.achieves.atom.args;
    std::vector<std::string> const& types =
        p_knowledge.getSchema()
            .predicates.at(p_recipe.achieves.atom.predicate)
            .types;
    for (std::size_t i = 0U; i < wanted.size(); ++i)
    {
        std::string const& arg = p_condition.atom.args[i];
        if (!arg.starts_with('?'))
        {
            continue;
        }
        auto const place = std::ranges::find(goal, arg);
        if (place == goal.end())
        {
            throw std::runtime_error(p_where + arg +
                                     " is not an argument of the goal");
        }
        // A box is never held: a condition on the wrong variable is false
        // for ever, and the recipe is skipped without a word.
        std::string const& type =
            types[static_cast<std::size_t>(place - goal.begin())];
        if (!isA(p_knowledge.getSchema(), type, wanted[i]) &&
            !isA(p_knowledge.getSchema(), wanted[i], type))
        {
            throw std::runtime_error(p_where + arg + " is a " + type +
                                     " in the goal, a " + wanted[i] + " here");
        }
    }
}

// -----------------------------------------------------------------------------
static void checkRecipe(Recipe const& p_recipe,
                        Knowledge const& p_knowledge,
                        MethodRunner& p_runner)
{
    std::string const where =
        "mission.recipes: " + toString(p_recipe.achieves) + ": ";
    auto const refuse = [&where](bool p_wrong, char const* p_why)
    {
        if (p_wrong)
        {
            throw std::runtime_error(where + p_why);
        }
    };
    std::vector<std::string> const& types =
        typesOf(p_knowledge, p_recipe.achieves, where);
    refuse(!p_recipe.achieves.positive, "a goal to reach is not negative");
    refuse(p_recipe.behavior_tree.empty() == !p_recipe.grafcet,
           "give one of a behavior tree and a GRAFCET");
    refuse(!(p_recipe.timeout.value() > 0.0), "the timeout must be positive");
    for (Literal const& condition : p_recipe.when)
    {
        checkCondition(p_recipe,
                       condition,
                       p_knowledge,
                       where + "when " + toString(condition) + ": ");
    }
    if (p_recipe.grafcet)
    {
        refuse(std::ranges::any_of(p_recipe.achieves.atom.args,
                                   [](std::string const& p_arg)
                                   { return p_arg.starts_with('?'); }),
               "a GRAFCET takes no argument: name the objects");
        refuse(p_recipe.grafcet->success.empty(),
               "the GRAFCET needs a success condition, or the recipe never "
               "ends");
        refuse(!p_recipe.grafcet->events.empty(),
               "the events of a GRAFCET are on the clock of the run, a recipe "
               "starts at any time");
        (void)p_runner.makeGrafcet(*p_recipe.grafcet);
        return;
    }
    // The tree with each object: a skill that one of them does not have is
    // found here, not when a person asks for it.
    p_runner.checkTree(p_recipe.behavior_tree,
                       bindingsOf(p_knowledge, p_recipe.achieves, types));
}

// -----------------------------------------------------------------------------
//! Checks what must stay true, and adds it for each object.
static void checkKept(Literal const& p_kept,
                      RoleSpec const& p_role,
                      Knowledge const& p_knowledge,
                      std::vector<Literal>& p_all)
{
    std::string const where = "mission.keep: " + toString(p_kept) + ": ";
    std::vector<std::string> const& types = typesOf(p_knowledge, p_kept, where);
    std::string const& predicate = p_kept.atom.predicate;
    if (!p_knowledge.canTell(predicate))
    {
        throw std::runtime_error(
            where + "the robot cannot see it: no observer "
                    "(PlanningDomain::observe) and no rule gives it");
    }
    if (p_knowledge.isOpaque(predicate) &&
        std::ranges::none_of(
            p_role.recipes,
            [&predicate](Recipe const& p_recipe)
            { return p_recipe.achieves.atom.predicate == predicate; }))
    {
        throw std::runtime_error(
            where + "the planner does not know how to restore it: a rule in "
                    "C++ or in a file of rules computes it. Write a :derived "
                    "rule in the domain, or a recipe that achieves it");
    }
    std::vector<Bindings> const objects =
        bindingsOf(p_knowledge, p_kept, types);
    if (objects.empty())
    {
        throw std::runtime_error(where + "the world has no such object");
    }
    for (Bindings const& bindings : objects)
    {
        p_all.push_back(bind(p_kept, bindings));
    }
}

// -----------------------------------------------------------------------------
std::vector<Literal> checkRole(RoleSpec& p_role,
                               PlanningDomain const& p_domain,
                               MethodRunner& p_runner)
{
    PlanExecutor const& planner = *p_runner.getPlanner();
    Knowledge const& knowledge = planner.getKnowledge();
    auto const complete = [&planner](char const* p_name, Goal p_goal)
    {
        if (isEmpty(p_goal))
        {
            return p_goal;
        }
        return robotik::require(
            within(p_name, planner.check(std::move(p_goal))));
    };
    p_role.goals = complete("mission.goals", std::move(p_role.goals));
    Goal rest = complete("mission.rest", { p_role.rest });
    if (!rest.variables.empty())
    {
        throw std::runtime_error("mission.rest: name the place, ?" +
                                 rest.variables.front().name +
                                 " is any object");
    }
    p_role.rest = std::move(rest.literals);
    checkServed(p_role, knowledge, p_domain.getOffered());
    for (Recipe const& recipe : p_role.recipes)
    {
        checkRecipe(recipe, knowledge, p_runner);
    }
    std::vector<Literal> kept;
    for (Literal const& literal : p_role.keep)
    {
        checkKept(literal, p_role, knowledge, kept);
    }
    return kept;
}

} // namespace robotik
