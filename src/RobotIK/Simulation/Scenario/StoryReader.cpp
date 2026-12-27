// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StoryReader.hpp"

#include "RobotIK/Common/Text.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <string_view>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! The message of a reader, with where it happened.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
//! Read one value as a number, or return an error message.
template <class Quantity = double>
static Result<Quantity> numberOf(ConfigNode const& p_node)
{
    std::optional<double> const value = p_node.asNumber();
    if (!value)
    {
        return failure("a number is expected");
    }
    return Quantity(*value);
}

// -----------------------------------------------------------------------------
//! A list of numbers [x, y] or [x, y, z].
static Result<Vector3> pointOf(ConfigNode const& p_node)
{
    ROBOTIK_TRY_LET(xyz, readEach(p_node, numberOf<double>));
    if (xyz.size() < 2U || xyz.size() > 3U)
    {
        return failure("a point is [x, y] or [x, y, z]");
    }
    return Vector3(xyz[0], xyz[1], xyz.size() == 3U ? xyz[2] : 0.0);
}

// -----------------------------------------------------------------------------
//! A target: a name (place, entity, entity.frame) or a point.
static Result<StoryTarget> targetOf(ConfigNode const& p_node)
{
    StoryTarget target;
    target.reference = p_node.scalar();
    if (p_node.isSequence())
    {
        ROBOTIK_TRY_ASSIGN(target.point, pointOf(p_node));
    }
    else if (target.reference.empty())
    {
        return failure(
            "a target is a place, an entity, entity.frame or [x, y]");
    }
    return target;
}

// -----------------------------------------------------------------------------
//! The only target of an action.
static Result<std::vector<StoryTarget>> oneTarget(ConfigNode const& p_node)
{
    ROBOTIK_TRY_LET(target, targetOf(p_node));
    return std::vector<StoryTarget>{ std::move(target) };
}

// -----------------------------------------------------------------------------
//! A time: a number, or [min, max] drawn at each run.
static Result<void> readDuration(ConfigNode const& p_node,
                                 StoryAction& p_action)
{
    if (p_node.isSequence())
    {
        ROBOTIK_TRY_LET(times, readEach(p_node, numberOf<Seconds>));
        if (times.size() != 2U || times[1] < times[0])
        {
            return failure("a time is a number or [min, max]");
        }
        p_action.duration = times[0];
        p_action.duration_max = times[1];
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(p_action.duration, numberOf<Seconds>(p_node));
    }
    return p_action.duration < Seconds(0.0) ? failure("a time is not negative")
                                            : success();
}

// -----------------------------------------------------------------------------
//! The speed of a move.
static Result<LinearVelocity> speedOf(ConfigNode const& p_node)
{
    double const speed = p_node.asNumber().value_or(0.0);
    if (!(speed > 0.0))
    {
        return failure("a positive number is expected");
    }
    return LinearVelocity(speed);
}

//! The words of @c gait:.
static constexpr std::initializer_list<std::pair<std::string_view, Gait>>
    GAITS = { { "walk", Gait::Walk }, { "run", Gait::Run } };

// -----------------------------------------------------------------------------
//! A name or a list of names (start, stop).
static Result<std::vector<std::string>> namesOf(ConfigNode const& p_node)
{
    std::vector<std::string> names;
    if (p_node.isScalar())
    {
        names.push_back(p_node.scalar());
    }
    for (ConfigNode const& item : p_node.items())
    {
        names.push_back(item.scalar());
    }
    if (names.empty() || std::ranges::find(names, "") != names.end())
    {
        return failure("a name or a list of names is expected");
    }
    return names;
}

// -----------------------------------------------------------------------------
//! @c text: of a @c say: one text, or @c { one_of: [texts] } drawn at each
//! run of the action.
static Result<void> readText(ConfigNode const& p_node, StoryAction& p_action)
{
    p_action.text = p_node.scalar();
    ROBOTIK_TRY(p_node.read("text", { { "one_of", p_action.texts } }));
    if (p_node.isMap() &&
        (p_action.texts.empty() ||
         std::ranges::find(p_action.texts, "") != p_action.texts.end()))
    {
        return failure("text: one_of takes a list of texts");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @return A map with this value only.
static ConfigNode named(std::string const& p_key, ConfigNode const& p_value)
{
    ConfigNode map;
    map.put(p_key, p_value);
    return map;
}

// -----------------------------------------------------------------------------
//! @return @p p_node, or a map that gives it as @p p_key: most actions are
//! written with their main value only, <tt>walk_to: desk</tt>.
static ConfigNode asMap(ConfigNode const& p_node, std::string const& p_key)
{
    return p_node.isMap() ? p_node : named(p_key, p_node);
}

// ****************************************************************************
//! The behaviors a story may call, and the calls being expanded.
struct Library
{
    //! Name -> the map of the behavior (parameters, actions).
    std::map<std::string, ConfigNode const*, std::less<>> behaviors;
    //! Behaviors being expanded, the outermost first: a loop is an error.
    std::vector<std::string> calls;
    //! What each actor knows (@c story.actors.<id>.knows), by actor id.
    std::map<std::string, ConfigNode, std::less<>> knows;
    //! The actor of the event being read; empty for an event of the world.
    std::string actor;
};

//! The key of an entry of a map, for the messages.
static constexpr auto FIRST = [](auto const& p_entry) -> std::string const&
{ return p_entry.first; };

// -----------------------------------------------------------------------------
//! The value of @c ${knows.x} for the actor of the event being read;
//! nothing for another name (an argument, a name of for_each).
static Result<std::optional<ConfigNode>> knowsOf(Library const& p_library,
                                                 std::string_view p_name)
{
    static constexpr std::string_view PREFIX = "knows.";
    if (!p_name.starts_with(PREFIX))
    {
        return std::optional<ConfigNode>();
    }
    std::string const key(p_name.substr(PREFIX.size()));
    if (p_library.actor.empty())
    {
        return failure("'${" + std::string(p_name) +
                       "}' is in an event without actor");
    }
    auto const actor = p_library.knows.find(p_library.actor);
    if (actor == p_library.knows.end())
    {
        return failure("'${" + std::string(p_name) + "}': the actor '" +
                       p_library.actor + "' knows nothing (story.actors." +
                       p_library.actor + ".knows)");
    }
    if (!actor->second.has(key))
    {
        return failure("'${" + std::string(p_name) + "}': the actor '" +
                       p_library.actor + "' does not know '" + key +
                       "' (it knows: " +
                       joined(actor->second.entries(), ", ", FIRST) + ")");
    }
    return std::optional<ConfigNode>(actor->second.at(key));
}

static Result<std::vector<StoryAction>> actionsOf(std::string const& p_where,
                                                  ConfigNode const& p_node,
                                                  std::string const& p_event,
                                                  Library& p_library);

static Result<void> appendActions(std::string const& p_where,
                                  ConfigNode const& p_item,
                                  std::string const& p_event,
                                  std::size_t p_index,
                                  Library& p_library,
                                  std::vector<StoryAction>& p_actions);

// ****************************************************************************
//! One action being read: what the file wrote, and the action it fills. The
//! errors do not name the action: @ref actionOf does.
// ****************************************************************************
struct ActionReader
{
    std::string const& keyword; //!< "walk_to".
    ConfigNode const& value;    //!< What stands under the keyword.
    std::string const& where;   //!< For the messages of the actions inside.
    std::string const& event;   //!< Id of the event.
    std::size_t index;          //!< Place of the action in its list.
    Library& library;           //!< To expand the branches.
    StoryAction& action;        //!< Filled.
};

// -----------------------------------------------------------------------------
//! @c walk_to, @c run_to: a target, or a map with its pace.
static Result<void> readWalkTo(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::WalkTo;
    action.gait = p_reader.keyword == "run_to" ? Gait::Run : Gait::Walk;
    return asMap(p_reader.value, "target")
        .read(p_reader.where,
              { { "target", action.targets, oneTarget },
                { "speed", action.speed, speedOf },
                { "gait", action.gait, GAITS },
                { "distance", action.distance },
                { "timeout", action.timeout } });
}

// -----------------------------------------------------------------------------
//! @c follow_path: a list of points, or a map with its pace.
static Result<void> readFollowPath(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::FollowPath;
    return asMap(p_reader.value, "points")
        .read(p_reader.where,
              { { "points", action.targets, each(targetOf) },
                { "loop", action.loop },
                { "speed", action.speed, speedOf },
                { "gait", action.gait, GAITS },
                { "timeout", action.timeout } });
}

// -----------------------------------------------------------------------------
//! @c follow: a target, or a map with the distance to keep, and @c beside: the
//! side of the target where the actor walks.
static Result<void> readFollow(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::Follow;
    action.distance = Length(1.0);
    ROBOTIK_TRY(asMap(p_reader.value, "target")
                    .read(p_reader.where,
                          { { "target", action.targets, oneTarget },
                            { "distance", action.distance },
                            { "beside",
                              action.beside,
                              { { "left", 1 }, { "right", -1 } } },
                            { "until", action.condition },
                            { "speed", action.speed, speedOf },
                            { "gait", action.gait, GAITS },
                            { "timeout", action.timeout } }));
    return action.beside != 0 && !action.targets.empty() &&
                   action.targets.back().point
               ? failure("beside needs an entity as target, not a point")
               : success();
}

// -----------------------------------------------------------------------------
//! @c turn_to: a target, or a map with a target or a heading.
static Result<void> readTurnTo(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::TurnTo;
    ROBOTIK_TRY(asMap(p_reader.value, "target")
                    .read(p_reader.where,
                          { { "target", action.targets, oneTarget },
                            { "heading", action.heading } }));
    return action.heading.has_value() != action.targets.empty()
               ? failure("turn_to takes a target or a heading (rad), not both")
               : success();
}

// -----------------------------------------------------------------------------
//! @c wait: a time, or two between which it is drawn.
static Result<void> readWait(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Wait;
    return readDuration(p_reader.value, p_reader.action);
}

// -----------------------------------------------------------------------------
//! @c wait_until: a condition, or a map with a timeout.
static Result<void> readWaitUntil(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::WaitUntil;
    ROBOTIK_TRY(asMap(p_reader.value, "condition")
                    .read(p_reader.where,
                          { { "condition", action.condition },
                            { "timeout", action.timeout } }));
    return action.condition.empty()
               ? failure("wait_until needs a condition, e.g. (> time 5)")
               : success();
}

// -----------------------------------------------------------------------------
//! @c say: a text, or a map with whom it is for, what it tells (slot: text
//! value) and what it asks for (a slot, or a list of slots).
static Result<void> readSay(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::Say;
    action.name = p_reader.event + "_" + std::to_string(p_reader.index + 1U);
    ConfigNode const node = asMap(p_reader.value, "text");
    ROBOTIK_TRY(node.read(p_reader.where,
                          { { "id", action.name },
                            "text",
                            { "to", action.to },
                            { "duration", action.duration },
                            { "tells", action.tells },
                            { "asks", action.asks } }));
    ROBOTIK_TRY(readText(node.at("text"), action));
    return action.text.empty() && action.texts.empty()
               ? failure("say needs a text")
               : success();
}

// -----------------------------------------------------------------------------
//! @c play: the role of a clip, or a map with its duration.
static Result<void> readPlay(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::Play;
    ROBOTIK_TRY(asMap(p_reader.value, "clip")
                    .read(p_reader.where,
                          { { "clip", action.name },
                            { "duration", action.duration },
                            { "loop", action.loop } }));
    return action.name.empty()
               ? failure("play needs a clip role, e.g. 'play: wave'")
               : success();
}

// -----------------------------------------------------------------------------
//! @c expression: a name, or a map with its weight.
static Result<void> readExpression(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = StoryAction::Type::Expression;
    action.value = 1.0;
    ROBOTIK_TRY(asMap(p_reader.value, "name")
                    .read(p_reader.where,
                          { { "name", action.name },
                            { "weight", action.value },
                            { "duration", action.duration } }));
    return action.name.empty() || action.value < 0.0 || action.value > 1.0
               ? failure("expression needs a name and a weight in [0, 1]")
               : success();
}

// -----------------------------------------------------------------------------
//! @c teleport: a pose.
static Result<void> readTeleport(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Teleport;
    if (!p_reader.value.isMap())
    {
        return failure(
            "teleport takes { position: [x, y, z], rpy: [r, p, y] }");
    }
    return named("pose", p_reader.value).get({ "pose", p_reader.action.pose });
}

// -----------------------------------------------------------------------------
//! @c show, @c hide: true or false.
static Result<void> readShow(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Show;
    std::string const& keyword = p_reader.keyword;
    ROBOTIK_TRY_LET(said, named(keyword, p_reader.value).flag(keyword, true));
    p_reader.action.value = said == (keyword == "show") ? 1.0 : 0.0;
    return success();
}

// -----------------------------------------------------------------------------
//! @c set, @c add: one variable and its value.
static Result<void> readVariable(ActionReader const& p_reader)
{
    StoryAction& action = p_reader.action;
    action.type = p_reader.keyword == "set" ? StoryAction::Type::Set
                                            : StoryAction::Type::Add;
    if (p_reader.value.entries().size() != 1U)
    {
        return failure(p_reader.keyword +
                       " takes one variable: { name: value }");
    }
    auto const& [name, amount] = p_reader.value.entries().front();
    action.name = name;
    ROBOTIK_TRY_ASSIGN(action.value, numberOf(amount));
    return success();
}

// -----------------------------------------------------------------------------
//! @c start, @c stop: the events.
static Result<void> readEvents(ActionReader const& p_reader)
{
    p_reader.action.type = p_reader.keyword == "start"
                               ? StoryAction::Type::Start
                               : StoryAction::Type::Stop;
    ROBOTIK_TRY_ASSIGN(p_reader.action.events, namesOf(p_reader.value));
    return success();
}

// -----------------------------------------------------------------------------
//! @c choose: branches, each with its weight. @c parallel, @c race: branches
//! played together; each one is one action, or a list of actions played in
//! order.
static Result<void> readBranches(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    bool const choose = keyword == "choose";
    action.type = choose                  ? StoryAction::Type::Choose
                  : keyword == "parallel" ? StoryAction::Type::Parallel
                                          : StoryAction::Type::Race;
    if (value.items().size() < (choose ? 1U : 2U))
    {
        return failure(choose ? "choose takes a list of { weight, actions }"
                              : keyword +
                                    " takes a list of two branches at least");
    }
    for (ConfigNode const& item : value.items())
    {
        std::string const inside =
            where + ", branch " + std::to_string(action.branches.size() + 1U);
        StoryBranch& branch = action.branches.emplace_back();
        ConfigNode list = item;
        if (choose)
        {
            ROBOTIK_TRY(
                item.read(inside, { { "weight", branch.weight }, "actions" }));
            if (!(branch.weight > 0.0))
            {
                return failure(inside + ": weight must be positive");
            }
            list = item.at("actions");
        }
        else if (!item.isSequence())
        {
            list = ConfigNode();
            list.push(item);
        }
        ROBOTIK_TRY_ASSIGN(branch.actions,
                           actionsOf(inside, list, event, library));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Another keyword: added by a scenario logic, or unknown. The mission tells
//! when it is built, once the logic added its actions.
static Result<void> readCustom(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Custom;
    p_reader.action.keyword = p_reader.keyword;
    p_reader.action.options = p_reader.value;
    return success();
}

// -----------------------------------------------------------------------------
//! Reads one action: a map with one keyword (walk_to: desk).
static Result<StoryAction> actionOf(std::string const& p_where,
                                    ConfigNode const& p_item,
                                    std::string const& p_event,
                                    std::size_t p_index,
                                    Library& p_library)
{
    using Reader = Result<void> (*)(ActionReader const&);
    static std::map<std::string_view, Reader> const READERS{
        { "walk_to", readWalkTo },
        { "run_to", readWalkTo },
        { "follow_path", readFollowPath },
        { "follow", readFollow },
        { "turn_to", readTurnTo },
        { "wait", readWait },
        { "wait_until", readWaitUntil },
        { "say", readSay },
        { "play", readPlay },
        { "expression", readExpression },
        { "teleport", readTeleport },
        { "show", readShow },
        { "hide", readShow },
        { "set", readVariable },
        { "add", readVariable },
        { "start", readEvents },
        { "stop", readEvents },
        { "choose", readBranches },
        { "parallel", readBranches },
        { "race", readBranches },
    };
    if (!p_item.isMap() || p_item.entries().size() != 1U)
    {
        return fail(
            p_where,
            "an action is a map with one keyword, e.g. 'walk_to: desk'");
    }
    auto const& [keyword, value] = p_item.entries().front();
    StoryAction action;
    action.where =
        "action " + std::to_string(p_index + 1U) + " (" + keyword + ")";
    std::string const where = p_where + ", " + action.where;
    auto const found = READERS.find(keyword);
    Reader const read = found == READERS.end() ? readCustom : found->second;
    ROBOTIK_TRY(within(
        where,
        read({ keyword, value, where, p_event, p_index, p_library, action })));
    using Type = StoryAction::Type;
    if ((action.type == Type::WalkTo || action.type == Type::Follow ||
         action.type == Type::FollowPath) &&
        action.targets.empty())
    {
        return fail(where, "it needs a target, or a list of points");
    }
    if (action.timeout < Seconds(0.0) || action.distance < Length(0.0))
    {
        return fail(where, "timeout and distance are not negative");
    }
    return action;
}

// -----------------------------------------------------------------------------
//! Copy @p_node and replace each @c ${name} with its argument (see
//! @ref substitute). The inputs of the scenario (@c ${input.x}) are already
//! replaced when the story is read.
static Result<ConfigNode>
substituted(std::string const& p_where,
            ConfigNode const& p_node,
            std::map<std::string, ConfigNode, std::less<>> const& p_args,
            Library const& p_library)
{
    Result<ConfigNode> copy = substitute(
        p_node,
        [&p_args, &p_library](
            std::string_view p_name) -> Result<std::optional<ConfigNode>>
        {
            if (p_name.starts_with("knows."))
            {
                return knowsOf(p_library, p_name);
            }
            auto const found = p_args.find(p_name);
            if (found == p_args.end())
            {
                return failure("'${" + std::string(p_name) +
                               "}' is no parameter of the behavior");
            }
            return std::optional<ConfigNode>(found->second);
        });
    return within(p_where, std::move(copy));
}

// -----------------------------------------------------------------------------
//! Expands a @c call: the actions of the behavior, with its arguments.
static Result<void> callOf(std::string const& p_where,
                           ConfigNode const& p_value,
                           std::string const& p_event,
                           std::size_t p_index,
                           Library& p_library,
                           std::vector<StoryAction>& p_actions)
{
    std::string name;
    std::string const number = "action " + std::to_string(p_index + 1U);
    ConfigNode const call = asMap(p_value, "behavior");
    ROBOTIK_TRY(call.read(p_where + ", " + number + " (call)",
                          { { "behavior", name }, "args" }));
    std::string const label = number + " (call " + name + ")";
    std::string const where = p_where + ", " + label;
    auto const found = p_library.behaviors.find(name);
    if (found == p_library.behaviors.end())
    {
        std::string const known = joined(p_library.behaviors, ", ", FIRST);
        return fail(where,
                    "no behavior '" + name +
                        "' (known: " + (known.empty() ? "none" : known) + ")");
    }
    if (std::ranges::find(p_library.calls, name) != p_library.calls.end())
    {
        return fail(where,
                    "a behavior that calls itself (" +
                        joined(p_library.calls, " -> ") + " -> " + name + ")");
    }

    // Parameters: a list (all needed) or a map of defaults (null: needed).
    ConfigNode const& definition = *found->second;
    ConfigNode const& parameters = definition.at("parameters");
    std::map<std::string, ConfigNode, std::less<>> values;
    std::vector<std::string> needed;
    for (ConfigNode const& item : parameters.items())
    {
        needed.push_back(item.scalar());
    }
    for (auto const& [parameter, fallback] : parameters.entries())
    {
        if (fallback.isNull())
        {
            needed.push_back(parameter);
        }
        else
        {
            values[parameter] = fallback;
        }
    }
    for (auto const& [key, value] : call.at("args").entries())
    {
        if (!values.contains(key) &&
            std::ranges::find(needed, key) == needed.end())
        {
            return fail(where,
                        "behavior '" + name + "' has no parameter '" + key +
                            "'");
        }
        values[key] = value;
    }
    for (std::string const& parameter : needed)
    {
        if (!values.contains(parameter))
        {
            return fail(where,
                        "behavior '" + name + "' needs the argument '" +
                            parameter + "'");
        }
    }
    ROBOTIK_TRY_LET(
        actions,
        substituted(where, definition.at("actions"), values, p_library));
    p_library.calls.push_back(name);
    ROBOTIK_TRY_LET(inner, actionsOf(where, actions, p_event, p_library));
    p_library.calls.pop_back();
    for (StoryAction& action : inner)
    {
        action.where = label + ", " + action.where;
        p_actions.push_back(std::move(action));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads one item of a list of actions: one action, or the actions of a
//! @c call.
static Result<void> appendActions(std::string const& p_where,
                                  ConfigNode const& p_item,
                                  std::string const& p_event,
                                  std::size_t p_index,
                                  Library& p_library,
                                  std::vector<StoryAction>& p_actions)
{
    if (p_item.isMap() && p_item.entries().size() == 1U &&
        p_item.entries().front().first == "call")
    {
        return callOf(p_where,
                      p_item.entries().front().second,
                      p_event,
                      p_index,
                      p_library,
                      p_actions);
    }
    ROBOTIK_TRY_LET(action,
                    actionOf(p_where, p_item, p_event, p_index, p_library));
    p_actions.push_back(std::move(action));
    return success();
}

// -----------------------------------------------------------------------------
//! Reads a list of actions.
static Result<std::vector<StoryAction>> actionsOf(std::string const& p_where,
                                                  ConfigNode const& p_node,
                                                  std::string const& p_event,
                                                  Library& p_library)
{
    if (!p_node.isSequence() || p_node.items().empty())
    {
        return fail(p_where, "actions must be a list of one action at least");
    }
    std::vector<StoryAction> actions;
    for (std::size_t i = 0; i < p_node.items().size(); ++i)
    {
        ROBOTIK_TRY(appendActions(
            p_where, p_node.items()[i], p_event, i, p_library, actions));
    }
    return actions;
}

// -----------------------------------------------------------------------------
//! Reads one event.
static Result<StoryEvent>
eventOf(ConfigNode const& p_node, std::size_t p_index, Library& p_library)
{
    StoryEvent event;
    event.id = p_node.text("id");
    std::string const where =
        "story, event '" +
        (event.id.empty() ? std::to_string(p_index + 1U) : event.id) + "'";
    ROBOTIK_TRY(p_node.read(where,
                            { "id",
                              { "actor", event.actor },
                              { "start", event.start },
                              { "after", event.after, namesOf },
                              { "delay", event.delay },
                              "repeat",
                              { "interrupt", event.interrupt },
                              { "stop_when", event.stop_when },
                              "actions" }));
    if (event.id.empty() || event.id.find_first_of(" ().") != std::string::npos)
    {
        return fail(where, "every event needs an id without space, '(' or '.'");
    }
    if (event.delay < Seconds(0.0))
    {
        return fail(where, "delay is not negative");
    }
    auto const repeat = p_node.count("repeat", 1U);
    bool const forever = p_node.text("repeat") == "forever";
    if (!forever && (!repeat || repeat.value() < 1U))
    {
        return fail(where, "repeat is a whole count of 1 at least, or forever");
    }
    event.repeat = forever ? 0U : repeat.value();
    ROBOTIK_TRY_ASSIGN(
        event.actions,
        actionsOf(where, p_node.at("actions"), event.id, p_library));
    return event;
}

// -----------------------------------------------------------------------------
//! Adds the places, variables and behaviors of one story map (a scenario,
//! or an imported file) to the story and the library.
static Result<void> readShared(std::string const& p_where,
                               ConfigNode const& p_node,
                               StorySpec& p_story,
                               Library& p_library)
{
    for (auto const& [name, value] : p_node.at("places").entries())
    {
        std::string const where = p_where + ", place '" + name + "'";
        StoryPlace place;
        if (value.isMap())
        {
            // A place that follows an entity: { of: robot, at: [1.2, 0.0] };
            // without 'at', the place is the entity itself.
            ROBOTIK_TRY(value.read(
                where, { { "of", place.of }, { "at", place.point, pointOf } }));
            if (place.of.empty())
            {
                return fail(where, "'of' names the entity the place follows");
            }
        }
        else
        {
            ROBOTIK_TRY_ASSIGN(place.point, within(where, pointOf(value)));
        }
        if (!p_story.places.emplace(name, place).second)
        {
            return fail(p_where,
                        "place '" + name +
                            "' is given twice (here and in an import)");
        }
    }
    for (auto const& [name, value] : p_node.at("variables").entries())
    {
        ROBOTIK_TRY_LET(
            number,
            within(p_where + ", variable '" + name + "'", numberOf(value)));
        if (!p_story.variables.emplace(name, number).second)
        {
            return fail(p_where,
                        "variable '" + name +
                            "' is given twice (here and in an import)");
        }
    }
    for (auto const& [name, value] : p_node.at("behaviors").entries())
    {
        std::string const where = p_where + ", behavior '" + name + "'";
        ROBOTIK_TRY(value.read(where, { "parameters", "actions" }));
        ConfigNode const& parameters = value.at("parameters");
        bool shape = parameters.isNull() || parameters.isSequence() ||
                     parameters.isMap();
        for (ConfigNode const& item : parameters.items())
        {
            shape = shape && item.isScalar() && !item.scalar().empty();
        }
        if (!shape)
        {
            return fail(
                where,
                "parameters is a list of names, or a map of names to defaults");
        }
        if (!value.at("actions").isSequence())
        {
            return fail(where, "actions must be a list of one action at least");
        }
        if (!p_library.behaviors.emplace(name, &value).second)
        {
            return fail(where, "is given twice (here and in an import)");
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<StorySpec> readStory(ConfigNode const& p_node,
                            std::vector<StoryImport> const& p_imports)
{
    StorySpec story;
    Library library;
    for (StoryImport const& import : p_imports)
    {
        ConfigNode const& shared = import.node.at("story");
        if (!shared.isMap())
        {
            return failure(import.file + ": no 'story:' section");
        }
        std::string const where = import.file + ": story";
        ROBOTIK_TRY(shared.read(where, { "places", "variables", "behaviors" }));
        ROBOTIK_TRY(readShared(where, shared, story, library));
    }
    if (p_node.isNull())
    {
        return story;
    }
    ROBOTIK_TRY(p_node.read(
        "story",
        { "imports", "places", "variables", "behaviors", "actors", "events" }));
    ROBOTIK_TRY(readShared("story", p_node, story, library));
    for (auto const& [id, actor] : p_node.at("actors").entries())
    {
        std::string const where = "story, actor '" + id + "'";
        ROBOTIK_TRY(actor.read(where, { "knows" }));
        if (!actor.at("knows").isMap())
        {
            return fail(where, "knows is a map of names to values");
        }
        library.knows.emplace(id, actor.at("knows"));
    }
    ConfigNode const& events = p_node.at("events");
    if (!events.isNull() && !events.isSequence())
    {
        return failure("story.events must be a list");
    }
    std::size_t index = 0U;
    for (std::size_t i = 0; i < events.items().size(); ++i)
    {
        // An event with for_each stands for one event per value.
        ROBOTIK_TRY_LET(copies,
                        within("story, event " + std::to_string(i + 1U),
                               expandForEach(events.items()[i])));
        for (ConfigNode const& copy : copies)
        {
            library.actor = copy.text("actor");
            ROBOTIK_TRY_LET(
                known,
                within("story, event '" + copy.text("id") + "'",
                       substitute(copy,
                                  [&library](std::string_view p_name)
                                  { return knowsOf(library, p_name); })));
            ROBOTIK_TRY_LET(event, eventOf(known, index, library));
            if (std::ranges::any_of(story.events,
                                    [&event](StoryEvent const& p_other) noexcept
                                    { return p_other.id == event.id; }))
            {
                return failure("story: two events have the id '" + event.id +
                               "' (with for_each, put ${name} in the id)");
            }
            story.events.push_back(std::move(event));
            ++index;
        }
    }
    return story;
}

} // namespace robotik
