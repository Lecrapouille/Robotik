// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Words.hpp
//! The words of a PDDL domain, for the C++ compiler: a goal that puts a table
//! on a cup does not compile.
//!
//! A goal written as text, @c "(on ?cup table1)", is read when the program
//! runs: a mistake is found when somebody asks for this goal. Here a program
//! says once which types and which predicates it uses, one line each, and
//! writes its goals and its questions with them. The compiler checks each use;
//! @ref robotik::PlanningDomain::expect compares these lines with the domain
//! file when the mission starts, so the two cannot drift apart.
//!
//! @code
//! // Cafe.hpp: the words of cafe.domain.pddl that this program uses.
//! namespace cafe
//! {
//! using Place = robotik::Entity<"place">;
//! using Item = robotik::Entity<"item">;
//! using Cup = robotik::Entity<"cup", Item>;          // cup - item
//! inline constexpr robotik::Predicate<Item, Place> on{ "on" };
//! inline constexpr robotik::Predicate<Cup> clean{ "clean" };
//! } // namespace cafe
//!
//! using namespace cafe;
//! p_mission.planning().expect(on, clean);            // in setup
//!
//! Place const table1{ "table1" };
//! Cup const cup = robotik::any<Cup>("cup");
//! mission.submit(on(Cup{ "red_cup" }, table1));      // this cup
//! mission.submit(clean(cup) && on(cup, table1));     // any clean cup
//! mission.submit(on(table1, cup));                   // does not compile
//! @endcode
//!
//! @par Contract
//! - Promises: these are the structures of a goal read from a text
//!   (@ref robotik::Goal), made without a text; nothing else reads them.
//! - Expects: the same names as in the domain file. The compiler knows the
//!   types, not the world: that @c table1 exists is checked when the goal is
//!   given.
//! - Not real time: a goal holds texts, it allocates.
//!
//! The file of the domain stays the source: a scenario, a rule in Prolog and
//! a language model read the same predicates, without C++. A program that
//! writes no goal needs none of this.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A text given to a template: @c Entity<"cup">.
//!
//! @code
//! constexpr robotik::FixedString TYPE = "cup";
//! static_assert(TYPE.view() == "cup");
//! @endcode
// ****************************************************************************
template <std::size_t N>
struct FixedString
{
    //! The characters and the final zero.
    std::array<char, N> chars{};

    //! @param p_text A string literal.
    constexpr FixedString(
        char const (&p_text)[N]) // NOLINT: implicit on purpose
    {
        std::copy_n(p_text, N, chars.begin());
    }

    //! @return The text without the final zero.
    [[nodiscard]] constexpr std::string_view view() const
    {
        return { chars.data(), N - 1U };
    }
};

// ****************************************************************************
//! An object of the world, with its PDDL type: an argument of a predicate or
//! of a dialog tool.
//!
//! In a tool, the model chooses among the entities of this type (or of a type
//! that derives from it); a value that is not one of them is refused and the
//! robot asks again, naming the choices.
//!
//! @code
//! using Thing = robotik::Entity<"thing">;
//! using Fruit = robotik::Entity<"fruit", Thing>;   // (:types fruit - thing)
//! Fruit const apple{ "apple" };
//! Thing const thing = apple;                       // a fruit is a thing
//!
//! tools.bind("take", "Take an object.",
//!     [](Thing p_object) { ... },
//!     robotik::Param{ .name = "object", .description = "The object to take" });
//! @endcode
//! @tparam TYPE The type in the domain.
//! @tparam PARENT The @ref Entity of the type above, when a program uses it.
// ****************************************************************************
template <FixedString TYPE, typename PARENT = void>
struct Entity
{
    //! Id of the entity, as written in the world file; @c ?name for
    //! @ref any object.
    std::string id;

    //! @return The PDDL type.
    [[nodiscard]] static constexpr std::string_view type()
    {
        return TYPE.view();
    }

    //! @return True when this type is @p OTHER, or derives from it.
    template <typename OTHER>
    [[nodiscard]] static constexpr bool isA()
    {
        if constexpr (std::is_void_v<PARENT>)
        {
            return type() == OTHER::type();
        }
        else
        {
            return type() == OTHER::type() || PARENT::template isA<OTHER>();
        }
    }

    //! The same object, seen as one of a parent type.
    template <FixedString OTHER, typename ABOVE>
        requires(isA<Entity<OTHER, ABOVE>>())
    operator Entity<OTHER, ABOVE>() const // NOLINT: implicit on purpose
    {
        return { id };
    }

    //! Adds each type and its parent, from this one up.
    static void
    listParents(std::vector<std::pair<std::string, std::string>>& p_parents)
    {
        if constexpr (!std::is_void_v<PARENT>)
        {
            p_parents.emplace_back(type(), PARENT::type());
            PARENT::listParents(p_parents);
        }
    }
};

// ----------------------------------------------------------------------------
//! Any object of a type: the planner chooses it, or @ref now says which one.
//! @code
//! auto const cup = robotik::any<Cup>("cup");
//! mission.submit(on(cup, table1));   // "(on ?cup table1)"
//! @endcode
//! @tparam ENTITY An @ref Entity.
//! @param p_name Its name in the goal; the same name is the same object.
// ----------------------------------------------------------------------------
template <typename ENTITY>
[[nodiscard]] ENTITY any(std::string_view p_name)
{
    return { "?" + lowerCase(p_name) };
}

// ****************************************************************************
//! One fact about objects, or its negation: what a @ref Predicate gives. It is
//! a goal by itself.
//!
//! @code
//! robotik::Goal const goal = !on(cup, table1);   // (not (on ?cup table1))
//! @endcode
// ****************************************************************************
struct Statement
{
    Literal literal{};                  //!< The fact.
    std::vector<Parameter> variables{}; //!< Type of its variables.

    //! The goal that has only this fact.
    operator Goal() const // NOLINT: implicit on purpose
    {
        return { .literals = { literal }, .variables = variables };
    }
};

//! @return The contrary fact.
[[nodiscard]] inline Statement operator!(Statement p_statement)
{
    p_statement.literal.positive = !p_statement.literal.positive;
    return p_statement;
}

// ----------------------------------------------------------------------------
//! @return Both together: a variable is the same object in the two.
// ----------------------------------------------------------------------------
[[nodiscard]] Goal operator&&(Goal p_left, Goal const& p_right);

// ----------------------------------------------------------------------------
//! Says which object a goal is about, by what is true before (@ref Goal::now).
//! @code
//! // The cup that is on table2 now, on table1. When several are there, the
//! // robot asks which one.
//! mission.submit(now(on(cup, table2)) && on(cup, table1));
//! @endcode
//! @param p_description What is true of the objects when the robot turns to
//!   this goal.
// ----------------------------------------------------------------------------
[[nodiscard]] Goal now(Goal p_description);

// ****************************************************************************
//! A predicate as a program declares it, to compare with the domain file.
//!
//! @code
//! auto const words = clean.getSchema();
//! words.types;     // { "cup" }
//! words.parents;   // { { "cup", "item" } }
//! @endcode
// ****************************************************************************
struct ExpectedPredicate
{
    std::string name;               //!< In lower case.
    std::vector<std::string> types; //!< Type of each argument.
    //! Each type named, and its parent.
    std::vector<std::pair<std::string, std::string>> parents{};
};

// ****************************************************************************
//! A predicate of the domain, as a function on its objects.
//!
//! @code
//! // (:predicates (on ?i - item ?p - place) ...)
//! inline constexpr robotik::Predicate<Item, Place> on{ "on" };
//! on(Cup{ "red_cup" }, Place{ "table1" });   // a cup is an item
//! on(Place{ "table1" }, Cup{ "red_cup" });   // does not compile
//! @endcode
//! @tparam ENTITIES The @ref Entity of each argument.
// ****************************************************************************
template <typename... ENTITIES>
struct Predicate
{
    //! Its name in the domain.
    std::string_view name;

    //! @return The fact for these objects.
    template <typename... OBJECTS>
        requires(sizeof...(OBJECTS) == sizeof...(ENTITIES) &&
                 (std::convertible_to<OBJECTS, ENTITIES> && ...))
    [[nodiscard]] Statement operator()(OBJECTS const&... p_objects) const
    {
        Statement fact{ .literal = {
                            { std::string(name), { p_objects.id... } } } };
        [[maybe_unused]] auto const declare =
            [&fact](std::string_view p_id, std::string_view p_type)
        {
            if (p_id.starts_with('?'))
            {
                fact.variables.push_back(
                    { std::string(p_id.substr(1U)), std::string(p_type) });
            }
        };
        (declare(p_objects.id, OBJECTS::type()), ...);
        return fact;
    }

    //! @return Its declaration, for @c PlanningDomain::expect.
    [[nodiscard]] ExpectedPredicate getSchema() const
    {
        ExpectedPredicate schema{ std::string(name),
                                  { std::string(ENTITIES::type())... } };
        (ENTITIES::listParents(schema.parents), ...);
        return schema;
    }
};

} // namespace robotik
