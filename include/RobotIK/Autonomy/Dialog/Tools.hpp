// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Tools.hpp
//! The things a person can ask the robot to do by talking to it: each tool is
//! a C++ function whose arguments a conversation fills before the call.
//!
//! A tool is bound once, as a Python decorator does: the types of the
//! arguments come from the signature of the function, their words for a
//! person from one @ref robotik::Param per argument. The registry gives a
//! language model the description of each tool (@ref robotik::ToolSpec), and
//! calls the function with the values the model found, once they are checked.
//! A tool does not run a skill itself: it returns a @ref robotik::Launch (run
//! a skill, reach a goal, say a sentence) that the mission carries out.
//!
//! @par Contract
//! - Promises: the arguments of a tool exist in one place, its C++
//!   signature; a wrong count of @ref robotik::Param does not compile; a
//!   value is converted and checked before the call (an object must be an
//!   entity of its PDDL type); a missing value is never invented.
//! - Expects: tools are bound before the conversation starts; a tool returns
//!   a @ref robotik::Launch.
//! - Errors: a duplicate tool name throws @c std::logic_error (a mistake in
//!   the code); a value given by a person or a model is a @c Result.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Planning/Pddl.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Hal/Clock.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace robotik
{

//! Values of the arguments of one call, as text, by argument name: what a
//! language model or a script gives. An argument not given is absent.
using ToolArgs = std::map<std::string, std::string, std::less<>>;

//! The objects the robot knows, by PDDL type: an object of type @c cube is
//! also listed under @c graspable and @c object when cube derives from them.
using ObjectsByType = std::map<std::string, std::vector<std::string>, std::less<>>;

// ****************************************************************************
//! An hour of the day, as an argument of a tool: "10:00".
//!
//! The conversation gives the hour of the mission clock to the model, so that
//! a person may say "at ten" or "in five minutes".
// ****************************************************************************
struct TimeOfDay
{
    //! Time since midnight.
    Seconds since_midnight{};
};

// ****************************************************************************
//! Compile-time text, to write a PDDL type as a template argument of
//! @ref Entity.
// ****************************************************************************
template <std::size_t N>
struct FixedString
{
    //! The characters and the final zero.
    std::array<char, N> chars{};

    //! @param p_text A string literal.
    constexpr FixedString(char const (&p_text)[N]) // NOLINT: implicit on purpose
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
//! An object of the world of a given PDDL type, as an argument of a tool.
//!
//! The model chooses among the entities of this type (or of a type that
//! derives from it); a value that is not one of them is refused and the
//! robot asks again, naming the choices.
//!
//! @code
//! tools.bind("take", "Take an object.",
//!     [](robotik::Entity<"graspable"> p_object) { ... },
//!     robotik::Param{ .name = "object", .description = "The object to take" });
//! @endcode
// ****************************************************************************
template <FixedString TYPE>
struct Entity
{
    //! Id of the entity, as written in the world file.
    std::string id;

    //! @return The PDDL type of the argument.
    [[nodiscard]] static constexpr std::string_view type()
    {
        return TYPE.view();
    }
};

// ****************************************************************************
//! The names of an enumeration given as the argument of a tool. Specialize it
//! with a @c values array of (value, name) pairs.
//!
//! @code
//! enum class Place { Toilets, MeetingRoom };
//! template <> struct robotik::ToolChoices<Place> {
//!     static constexpr std::array<std::pair<Place, std::string_view>, 2> values{ {
//!         { Place::Toilets, "toilets" }, { Place::MeetingRoom, "meeting_room" } } };
//! };
//! @endcode
// ****************************************************************************
template <typename E>
struct ToolChoices;

// ****************************************************************************
//! Words for a person about one argument of a tool. Its type is not here: it
//! comes from the C++ signature of the tool.
// ****************************************************************************
struct Param
{
    //! Name of the argument, as the model writes it.
    std::string name;
    //! What it is, for the model: "the object to take".
    std::string description{};
    //! Question asked when it is missing; empty: the model phrases one.
    std::string question{};
    //! Values a person may say, to help the model.
    std::vector<std::string> examples{};
    //! Value used when nobody says one: the argument is never asked.
    std::optional<std::string> fallback{};
};

// ****************************************************************************
//! The kind of value of an argument, as a model sees it.
// ****************************************************************************
enum class ParamType : std::uint8_t
{
    Text,    //!< Words.
    Integer, //!< A whole number.
    Number,  //!< A number, with a unit when @ref ParamSpec::unit is set.
    Boolean, //!< Yes or no.
    Time,    //!< An hour of the day, HH:MM.
    Entity,  //!< An object of the world of the PDDL type @ref ParamSpec::kind.
    Choice,  //!< One of @ref ParamSpec::choices.
};

// ----------------------------------------------------------------------------
//! @return "text", "integer", "number", "boolean", "time", "entity", "choice".
// ----------------------------------------------------------------------------
[[nodiscard]] char const* toString(ParamType p_type);

// ****************************************************************************
//! One argument of a tool as a model sees it: the type from C++ and the
//! words from @ref Param.
//!
//! Nobody writes it by hand for a C++ tool: @ref DialogTools::bind makes one
//! per argument of the function. A goal made from the domain
//! (@ref bindGoals) writes them from the types of its predicate.
//!
//! @code
//! tools.bind("put", "Put an object into a bin.",
//!     [](robotik::Entity<"graspable"> p_object, std::optional<robotik::Length> p_height)
//!     { ... },
//!     robotik::Param{ .name = "object", .description = "The object to move",
//!                     .question = "Which object?" },
//!     robotik::Param{ .name = "height", .description = "Height of the drop" });
//!
//! robotik::ToolSpec const& put = *tools.findSpec("put");
//! robotik::ParamSpec const& object = put.params[0];
//! object.type;     // ParamType::Entity
//! object.kind;     // "graspable": the model chooses among these entities
//! object.required; // true: the robot asks "Which object?" when it is missing
//! robotik::ParamSpec const& height = put.params[1];
//! height.type;     // ParamType::Number
//! height.unit;     // "m": the model gives meters
//! height.required; // false: a std::optional, never asked
//! @endcode
//!
//! The choices of an entity are the objects the robot knows now: they are
//! filled when the tools are given to the model
//! (@ref DialogTools::getSpecs), not when the tool is bound.
// ****************************************************************************
struct ParamSpec
{
    std::string name;                      //!< Name of the argument.
    std::string description{};             //!< What it is.
    ParamType type = ParamType::Text;      //!< Kind of value.
    std::string unit{};                    //!< SI unit of a number ("m", "s").
    std::string kind{};                    //!< PDDL type of an entity.
    std::vector<std::string> choices{};    //!< Allowed values (entities, enumeration).
    bool required = true;                  //!< False for a @c std::optional.
    std::string question{};                //!< Asked when missing; may be empty.
    std::vector<std::string> examples{};   //!< Values a person may say.
    std::optional<std::string> fallback{}; //!< Used when not said.
    std::optional<std::string> constant{}; //!< The only value: never another.
};

// ****************************************************************************
//! A tool as a model sees it: its name, what it does, its arguments. The
//! HTTP models write it as a JSON schema; @c robotik-run @c --tools prints
//! them.
//!
//! @code
//! for (robotik::ToolSpec const& tool : tools.getSpecs(objects))
//!     std::cout << tool.name << ": " << tool.description << " ("
//!               << tool.params.size() << " arguments)\n";
//! // put: Put an object into a bin. (2 arguments)
//! // achieve_in: Make (in ...) true: resting inside the bin. (2 arguments)
//! @endcode
// ****************************************************************************
struct ToolSpec
{
    std::string name;              //!< Name the model calls.
    std::string description;       //!< What the tool does, for the model.
    std::vector<ParamSpec> params; //!< Its arguments, in the order of the function.
    //! True when a required argument the person does not know can stay
    //! open (a goal generated from the domain: "any cube"); false: the
    //! robot says it cannot do it.
    bool accepts_waived = false;
    //! True for a tool that answers a question of the robot: the model sees it
    //! only while the robot waits for this answer.
    bool answers_only = false;
};

// ****************************************************************************
//! What a tool asks the mission to do. Built by the functions below.
//!
//! @code
//! return robotik::Launch::achieve(robotik::Literal{ { "in", { p_object.id, "box" } } });
//! @endcode
// ****************************************************************************
struct Launch
{
    //! What to do.
    enum class Kind : std::uint8_t
    {
        Skill,   //!< Run the skill @ref name.
        Achieve, //!< Reach @ref goal.
        Learn,   //!< Believe the literals of @ref goal: a person told them.
        Say,     //!< Say @ref text: an answer, no action.
        Refuse,  //!< Say why the robot does not do it (@ref text).
        Choose,  //!< The goal that waits is about the object @ref name.
    };

    Kind kind = Kind::Say;            //!< What to do.
    std::string name{};               //!< Skill to run, or object chosen.
    Goal goal{};                      //!< What to reach, or facts told.
    std::string text{};               //!< Sentence to say.

    //! @param p_name Skill to run (its name in the scheduler).
    [[nodiscard]] static Launch skill(std::string p_name);
    //! @param p_goal What to reach; a variable in it is any object that fits.
    [[nodiscard]] static Launch achieve(Goal p_goal);
    //! @param p_goal The usual goal: one fact to make true.
    [[nodiscard]] static Launch achieve(Literal p_goal);
    //! @param p_fact What a person told the robot.
    [[nodiscard]] static Launch learn(Literal p_fact);
    //! @param p_object The answer to "which one?"; empty: any of them.
    [[nodiscard]] static Launch choose(std::string p_object);
    //! @param p_text Words to say; nothing is run.
    [[nodiscard]] static Launch say(std::string p_text);
    //! @param p_why Why the robot does not do it.
    [[nodiscard]] static Launch refuse(std::string p_why);
};

// ****************************************************************************
//! Something wrong in the arguments of a call: the conversation asks again.
// ****************************************************************************
struct ToolProblem
{
    //! Why the argument cannot be used.
    enum class Kind : std::uint8_t
    {
        Missing, //!< Required, not said, no fallback.
        Invalid, //!< Said, but not a value of its type.
    };

    Kind kind = Kind::Missing;         //!< Missing or invalid.
    std::string param;                 //!< Name of the argument.
    std::string why{};                 //!< For a person: "'green_cube' is not a graspable".
    std::vector<std::string> choices{}; //!< Values the person may choose.
};

namespace detail
{
// ----------------------------------------------------------------------------
//! Argument types and arity of a function, a function pointer or a lambda.
template <typename F>
struct FunctionTraits: FunctionTraits<decltype(&F::operator())>
{
};

template <typename R, typename... A>
struct FunctionTraits<R (*)(A...)>
{
    using Return = R;
    using Arguments = std::tuple<std::decay_t<A>...>;
    static constexpr std::size_t ARITY = sizeof...(A);
};

template <typename C, typename R, typename... A>
struct FunctionTraits<R (C::*)(A...) const>: FunctionTraits<R (*)(A...)>
{
};

template <typename C, typename R, typename... A>
struct FunctionTraits<R (C::*)(A...)>: FunctionTraits<R (*)(A...)>
{
};

//! True for @c std::optional<T>.
template <typename T>
struct IsOptional: std::false_type
{
};
template <typename T>
struct IsOptional<std::optional<T>>: std::true_type
{
};

//! True for an @ref Entity.
template <typename T>
struct IsEntity: std::false_type
{
};
template <FixedString TYPE>
struct IsEntity<Entity<TYPE>>: std::true_type
{
};

//! True for an enumeration with @ref ToolChoices.
template <typename T>
concept HasChoices = std::is_enum_v<T> && requires {
    ToolChoices<T>::values;
};

//! SI unit of a quantity accepted as an argument; empty: not a quantity.
template <typename T>
constexpr std::string_view unitOf()
{
    if constexpr (std::is_same_v<T, Length>)
        return "m";
    else if constexpr (std::is_same_v<T, Seconds>)
        return "s";
    else if constexpr (std::is_same_v<T, Radians>)
        return "rad";
    else if constexpr (std::is_same_v<T, LinearVelocity>)
        return "m/s";
    else if constexpr (std::is_same_v<T, AngularVelocity>)
        return "rad/s";
    else
        return "";
}

//! Reads a whole number; fails with a sentence for a person.
Result<long long> parseInteger(std::string_view p_text);
//! Reads a number; fails with a sentence for a person.
Result<double> parseNumber(std::string_view p_text);
//! Reads yes / no (true, false, oui, non...); fails with a sentence.
Result<bool> parseBoolean(std::string_view p_text);
//! Checks that @p p_text is an object of type @p p_type.
Result<std::string> parseEntity(std::string_view p_text,
                                std::string_view p_type,
                                ObjectsByType const& p_objects);
//! Checks that @p p_text is one of @p p_choices.
Result<std::size_t> parseChoice(std::string_view p_text,
                                std::span<std::string const> p_choices);
//! @return @p p_text without spaces around it.
std::string_view trim(std::string_view p_text);

//! Fills the type part of the description of an argument of type @p T.
template <typename T>
void describe(ParamSpec& p_spec)
{
    if constexpr (IsOptional<T>::value)
    {
        describe<typename T::value_type>(p_spec);
        p_spec.required = false;
    }
    else if constexpr (std::is_same_v<T, std::string>)
        p_spec.type = ParamType::Text;
    else if constexpr (std::is_same_v<T, bool>)
        p_spec.type = ParamType::Boolean;
    else if constexpr (std::is_integral_v<T>)
        p_spec.type = ParamType::Integer;
    else if constexpr (std::is_floating_point_v<T>)
        p_spec.type = ParamType::Number;
    else if constexpr (!unitOf<T>().empty())
    {
        p_spec.type = ParamType::Number;
        p_spec.unit = std::string(unitOf<T>());
    }
    else if constexpr (std::is_same_v<T, TimeOfDay>)
        p_spec.type = ParamType::Time;
    else if constexpr (IsEntity<T>::value)
    {
        p_spec.type = ParamType::Entity;
        p_spec.kind = std::string(T::type());
    }
    else if constexpr (HasChoices<T>)
    {
        p_spec.type = ParamType::Choice;
        for (auto const& [value, name] : ToolChoices<T>::values)
        {
            p_spec.choices.emplace_back(name);
        }
    }
    else
    {
        static_assert(sizeof(T) == 0U,
                      "this type cannot be an argument of a tool: use "
                      "std::string, a number, bool, a quantity (Length, "
                      "Seconds...), TimeOfDay, Entity<\"type\">, an enum "
                      "with ToolChoices, or std::optional of one of them");
    }
}

//! Converts the text of an argument of type @p T (not optional).
template <typename T>
Result<T> parse(ParamSpec const& p_spec,
                std::string_view p_text,
                ObjectsByType const& p_objects)
{
    if constexpr (std::is_same_v<T, std::string>)
        return std::string(trim(p_text));
    else if constexpr (std::is_same_v<T, bool>)
        return parseBoolean(p_text);
    else if constexpr (std::is_integral_v<T>)
    {
        ROBOTIK_TRY_LET(value, parseInteger(p_text));
        return static_cast<T>(value);
    }
    else if constexpr (std::is_floating_point_v<T>)
    {
        ROBOTIK_TRY_LET(value, parseNumber(p_text));
        return static_cast<T>(value);
    }
    else if constexpr (!unitOf<T>().empty())
    {
        ROBOTIK_TRY_LET(value, parseNumber(p_text));
        return T(value);
    }
    else if constexpr (std::is_same_v<T, TimeOfDay>)
    {
        ROBOTIK_TRY_LET(value, parseTimeOfDay(trim(p_text)));
        return TimeOfDay{ value };
    }
    else if constexpr (IsEntity<T>::value)
    {
        ROBOTIK_TRY_LET(id, parseEntity(p_text, T::type(), p_objects));
        return T{ id };
    }
    else
    {
        static_assert(HasChoices<T>);
        ROBOTIK_TRY_LET(index, parseChoice(p_text, p_spec.choices));
        return ToolChoices<T>::values[index].first;
    }
}

//! The text of an argument: what was said, else its fallback.
std::optional<std::string_view> textOf(ParamSpec const& p_spec,
                                       ToolArgs const& p_args);

//! Reads the argument @p p_spec of type @p T from what was said.
template <typename T>
Result<T> read(ParamSpec const& p_spec,
               ToolArgs const& p_args,
               ObjectsByType const& p_objects)
{
    std::optional<std::string_view> const text = textOf(p_spec, p_args);
    if constexpr (IsOptional<T>::value)
    {
        if (!text)
        {
            return T{};
        }
        ROBOTIK_TRY_LET(value,
                        parse<typename T::value_type>(p_spec, *text, p_objects));
        return T{ std::move(value) };
    }
    else
    {
        if (!text)
        {
            return failure("the argument '" + p_spec.name + "' is missing");
        }
        return parse<T>(p_spec, *text, p_objects);
    }
}

//! Reads every argument, then calls the function; the first error wins.
template <typename Fn, typename Arguments, std::size_t... I>
Result<Launch> invoke(Fn& p_fn,
                      [[maybe_unused]] std::span<ParamSpec const> p_params,
                      ToolArgs const& p_args,
                      ObjectsByType const& p_objects,
                      std::index_sequence<I...>)
{
    std::tuple<Result<std::tuple_element_t<I, Arguments>>...> values{
        read<std::tuple_element_t<I, Arguments>>(p_params[I], p_args, p_objects)...
    };
    std::string error;
    (
        [&]
        {
            if (error.empty() && !std::get<I>(values))
            {
                error = std::get<I>(values).error();
            }
        }(),
        ...);
    if (!error.empty())
    {
        return failure(error);
    }
    return p_fn(std::get<I>(values).take()...);
}

//! Checks one argument of type @p T without calling anything.
template <typename T>
Result<void> check(ParamSpec const& p_spec,
                   std::string_view p_text,
                   ObjectsByType const& p_objects)
{
    if constexpr (IsOptional<T>::value)
    {
        return check<typename T::value_type>(p_spec, p_text, p_objects);
    }
    else
    {
        ROBOTIK_TRY_LET(parsed, parse<T>(p_spec, p_text, p_objects));
        return success();
    }
}
} // namespace detail

// ****************************************************************************
//! The tools a person may ask for, bound once in C++.
//!
//! Why: a language model must know what the robot can do and which
//! arguments each action takes; writing them in a second place (a YAML, a
//! JSON schema) lets the two drift apart. When: in the setup of a scenario
//! logic, before the conversation starts. How: @ref bind takes a function and
//! one @ref Param per argument; @ref getSpecs gives the model the tools;
//! @ref check tells what is missing or wrong in a call; @ref call converts
//! the texts and calls the function. Limits: a tool returns a @ref Launch,
//! it does not wait for the robot; arguments are values, not references.
//!
//! @code
//! robotik::DialogTools tools;
//! tools.bind("put", "Put an object into a bin.",
//!     [](robotik::Entity<"graspable"> p_object, robotik::Entity<"bin"> p_bin) {
//!         return robotik::Launch::achieve(
//!             robotik::Literal{ { "in", { p_object.id, p_bin.id } } });
//!     },
//!     robotik::Param{ .name = "object", .description = "The object to move" },
//!     robotik::Param{ .name = "bin", .description = "Where to put it", .fallback = "box" });
//! @endcode
// ****************************************************************************
class DialogTools
{
public:

    //! The type-erased call of one tool: its arguments as bound now (with
    //! the fallbacks set later), the values said, the objects, the waived.
    using Invoker = std::function<Result<Launch>(std::span<ParamSpec const>,
                                                 ToolArgs const&,
                                                 ObjectsByType const&,
                                                 std::span<std::string const>)>;
    //! The type-erased check of one argument.
    using Checker = std::function<Result<void>(std::string_view, ObjectsByType const&)>;

    // -------------------------------------------------------------------------
    //! Binds a function as a tool. Its arguments take their types from the
    //! signature of @p p_fn and their words from @p p_params, in the same
    //! order: a wrong count does not compile.
    //! @param p_name Name the model calls.
    //! @param p_description What the tool does, for the model.
    //! @param p_fn A function, a function pointer or a lambda returning a
    //!   @ref Launch.
    //! @param p_params One @ref Param per argument of @p p_fn.
    //! @throws std::logic_error when the name is taken or a name of
    //!   @p p_params is empty or repeated.
    // -------------------------------------------------------------------------
    template <typename Fn, typename... Params>
    void bind(std::string p_name,
              std::string p_description,
              Fn p_fn,
              Params... p_params)
    {
        using Traits = detail::FunctionTraits<std::decay_t<Fn>>;
        using Arguments = typename Traits::Arguments;
        static_assert(std::is_same_v<typename Traits::Return, Launch>,
                      "a tool returns a robotik::Launch");
        static_assert((std::is_same_v<Params, Param> && ...),
                      "give one robotik::Param per argument");
        static_assert(sizeof...(Params) == Traits::ARITY,
                      "give exactly one robotik::Param per argument of the "
                      "function, in the same order");
        constexpr std::size_t N = Traits::ARITY;
        std::array<Param, N> texts{ std::move(p_params)... };
        ToolSpec spec{ std::move(p_name), std::move(p_description), {} };
        std::vector<Checker> checkers;
        [&]<std::size_t... I>(std::index_sequence<I...>)
        {
            (
                [&]
                {
                    using T = std::tuple_element_t<I, Arguments>;
                    ParamSpec param{ .name = texts[I].name,
                                     .description = texts[I].description,
                                     .question = texts[I].question,
                                     .examples = texts[I].examples,
                                     .fallback = texts[I].fallback };
                    detail::describe<T>(param);
                    spec.params.push_back(std::move(param));
                    checkers.push_back(
                        [param = spec.params.back()](std::string_view p_text,
                                                     ObjectsByType const& p_objects)
                        { return detail::check<T>(param, p_text, p_objects); });
                }(),
                ...);
        }(std::make_index_sequence<N>{});
        Invoker invoker =
            [fn = std::move(p_fn)](std::span<ParamSpec const> p_specs,
                                   ToolArgs const& p_args,
                                   ObjectsByType const& p_objects,
                                   std::span<std::string const>) mutable
        {
            return detail::invoke<std::decay_t<Fn>, Arguments>(
                fn, p_specs, p_args, p_objects, std::make_index_sequence<N>{});
        };
        add(std::move(spec), std::move(invoker), std::move(checkers));
    }

    // -------------------------------------------------------------------------
    //! Binds a goal of the planner as a tool: the call reaches
    //! @c (p_predicate a b ...), each argument an entity of its PDDL type.
    //! An argument the person does not know stays open: the goal becomes
    //! @c (exists (?b - bin) (in red_cube ?b)) and the planner chooses.
    //! @param p_name Name the model calls.
    //! @param p_description What the goal means, for the model.
    //! @param p_predicate PDDL predicate.
    //! @param p_params One argument per argument of the predicate, in order;
    //!   @c type is set to @ref ParamType::Entity, @c kind must be the PDDL
    //!   type.
    //! @throws std::logic_error as @ref bind, or when an argument has no
    //!   @c kind.
    // -------------------------------------------------------------------------
    void bindGoal(std::string p_name,
                  std::string p_description,
                  std::string p_predicate,
                  std::vector<ParamSpec> p_params);

    // -------------------------------------------------------------------------
    //! Binds a fact a person may tell as a tool: the call teaches
    //! @c (p_predicate a b ...) to the robot (@ref Launch::learn). Every
    //! argument is required: half a fact teaches nothing.
    //! @param p_name Name the model calls.
    //! @param p_description What the fact means, for the model.
    //! @param p_predicate PDDL predicate.
    //! @param p_params As for @ref bindGoal.
    //! @throws std::logic_error as @ref bindGoal.
    // -------------------------------------------------------------------------
    void bindFact(std::string p_name,
                  std::string p_description,
                  std::string p_predicate,
                  std::vector<ParamSpec> p_params);

    // -------------------------------------------------------------------------
    //! Binds the answer to "which one?" (@ref Launch::choose). The model sees
    //! this tool only while the robot asks; a person who does not mind gives
    //! any of the objects.
    //! @param p_name Name the model calls.
    //! @param p_description What the answer is, for the model.
    //! @param p_param The object; its @c kind is the key of the objects to
    //!   choose from in @ref ObjectsByType.
    //! @throws std::logic_error as @ref bindGoal.
    // -------------------------------------------------------------------------
    void bindChoice(std::string p_name,
                    std::string p_description,
                    ParamSpec p_param);

    // -------------------------------------------------------------------------
    //! Gives an argument a value used when nobody says one: the robot never
    //! asks for it ("the bin" is always @c box). Replaces the fallback given
    //! at @ref bind.
    //! @param p_tool A bound tool.
    //! @param p_param One of its arguments.
    //! @param p_value The value, checked against the type of the argument.
    //! @param p_objects Objects the robot knows, to check an entity.
    //! @return A failure naming an unknown tool or argument, or a value that
    //!   is not of its type.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> setFallback(std::string_view p_tool,
                                           std::string_view p_param,
                                           std::string p_value,
                                           ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Gives an argument its only value. A fallback is what the robot takes
    //! when nobody says anything; a constant is a limit: nobody changes it,
    //! neither the person nor the model. The robot never asks for it, the
    //! model is told so, and @ref call refuses another value rather than do
    //! something else than what was asked.
    //! @param p_tool A bound tool.
    //! @param p_param One of its arguments.
    //! @param p_value The value, checked as for @ref setFallback.
    //! @param p_objects Objects the robot knows, to check an entity.
    //! @return As @ref setFallback.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> setConstant(std::string_view p_tool,
                                           std::string_view p_param,
                                           std::string p_value,
                                           ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Words that call a tool at once, without the model: "stop", "halt".
    //! The tool must take no required argument. A word matches a sentence
    //! that holds it as a whole word, whatever the case.
    //! @param p_tool A bound tool.
    //! @param p_words Words, in every language the robot hears.
    //! @throws std::logic_error for an unknown tool or one with required
    //!   arguments.
    // -------------------------------------------------------------------------
    void keywords(std::string_view p_tool, std::vector<std::string> p_words);

    // -------------------------------------------------------------------------
    //! @param p_sentence What a person said.
    //! @return The tool whose keyword the sentence holds, or empty.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string matchKeyword(std::string_view p_sentence) const;

    // -------------------------------------------------------------------------
    //! What is missing or wrong in a call, in the order of the arguments.
    //! A required argument not said and without fallback is missing; a value
    //! said that is not of its type is invalid. Optional arguments are never
    //! missing.
    //! @param p_tool A bound tool.
    //! @param p_args Values said, by name; names unknown to the tool are
    //!   ignored.
    //! @param p_objects Objects the robot knows, by PDDL type.
    //! @param p_waived Arguments the person said they do not know: not
    //!   missing (the call fails if one of them is required).
    //! @return The problems; empty when the tool can be called.
    //! @throws std::logic_error for an unknown tool.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ToolProblem>
    check(std::string_view p_tool,
          ToolArgs const& p_args,
          ObjectsByType const& p_objects,
          std::span<std::string const> p_waived = {}) const;

    // -------------------------------------------------------------------------
    //! Converts the values and calls the tool.
    //! @param p_tool A bound tool.
    //! @param p_args Values said, by name.
    //! @param p_objects Objects the robot knows, by PDDL type.
    //! @param p_waived Arguments the person does not know: a tool that
    //!   @ref ToolSpec::accepts_waived leaves them open.
    //! @return What the mission must do, or why the call is not possible.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<Launch>
    call(std::string_view p_tool,
         ToolArgs const& p_args,
         ObjectsByType const& p_objects,
         std::span<std::string const> p_waived = {}) const;

    // -------------------------------------------------------------------------
    //! @param p_tool Name of a tool.
    //! @return Its description, or null when no tool has this name.
    // -------------------------------------------------------------------------
    [[nodiscard]] ToolSpec const* findSpec(std::string_view p_tool) const;

    // -------------------------------------------------------------------------
    //! @param p_objects Objects the robot knows: they fill the choices of the
    //!   arguments that are entities.
    //! @return Every tool, in the order bound, as a model sees it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<ToolSpec>
    getSpecs(ObjectsByType const& p_objects) const;

    // -------------------------------------------------------------------------
    //! @return The number of tools bound.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countTools() const
    {
        return m_tools.size();
    }

private:

    //! A bound tool.
    struct Entry
    {
        ToolSpec spec;                 //!< As a model sees it.
        Invoker invoke;                //!< Converts and calls.
        std::vector<Checker> checkers; //!< One per argument.
    };

    //! Adds a tool; throws on a duplicate or bad argument name.
    void add(ToolSpec p_spec, Invoker p_invoke, std::vector<Checker> p_checkers);
    //! @return The entry of a tool; throws std::logic_error when unknown.
    [[nodiscard]] Entry const& require(std::string_view p_tool) const;
    //! Checks a value and writes it in @p p_field of an argument.
    [[nodiscard]] Result<void>
    setValue(std::string_view p_tool,
             std::string_view p_param,
             std::string const& p_value,
             ObjectsByType const& p_objects,
             std::optional<std::string> ParamSpec::* p_field);

    //! Tools, in the order bound.
    std::vector<Entry> m_tools;
    //! Keyword (lower case) -> tool name.
    std::vector<std::pair<std::string, std::string>> m_keywords;
};

} // namespace robotik
