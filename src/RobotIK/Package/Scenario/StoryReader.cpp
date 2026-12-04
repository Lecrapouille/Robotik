// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StoryReader.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <string_view>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
/// The message of a reader, with where it happened.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
/// Read one value as a number, or return an error message.
template <class Quantity = double>
static Result<Quantity> numberOf(std::string const& p_where,
                                 ConfigNode const& p_node)
{
    std::optional<double> const value = p_node.asNumber();
    if (!p_node.isScalar() || !value)
    {
        return fail(p_where, "a number is expected");
    }
    return Quantity(*value);
}

// -----------------------------------------------------------------------------
/// Read one value as true or false, or return an error message.
static Result<bool> booleanOf(std::string const& p_where,
                              ConfigNode const& p_node)
{
    if (p_node.isScalar())
    {
        std::string const& text = p_node.scalar();
        if (text == "true" || text == "yes" || text == "on" || text == "1")
        {
            return true;
        }
        if (text == "false" || text == "no" || text == "off" || text == "0")
        {
            return false;
        }
    }
    return fail(p_where, "true or false is expected");
}

// -----------------------------------------------------------------------------
/// A list of numbers [x, y] or [x, y, z].
static Result<Vector3> pointOf(std::string const& p_where,
                               ConfigNode const& p_node)
{
    std::vector<ConfigNode> const& items = p_node.items();
    if (!p_node.isSequence() || items.size() < 2U || items.size() > 3U)
    {
        return fail(p_where, "a point is [x, y] or [x, y, z]");
    }
    std::array<double, 3> xyz{ 0.0, 0.0, 0.0 };
    for (std::size_t i = 0; i < items.size(); ++i)
    {
        ROBOTIK_TRY_ASSIGN(xyz[i], numberOf(p_where, items[i]));
    }
    return Vector3(xyz[0], xyz[1], xyz[2]);
}

// -----------------------------------------------------------------------------
/// A target: a name (place, entity, entity.frame) or a point.
static Result<StoryTarget> targetOf(std::string const& p_where,
                                    ConfigNode const& p_node)
{
    StoryTarget target;
    if (p_node.isScalar() && !p_node.scalar().empty())
    {
        target.reference = p_node.scalar();
        return target;
    }
    if (p_node.isSequence())
    {
        ROBOTIK_TRY_ASSIGN(target.point, pointOf(p_where, p_node));
        return target;
    }
    return fail(p_where,
                "a target is a place, an entity, entity.frame or [x, y]");
}

// -----------------------------------------------------------------------------
/// A time: a number, or [min, max] drawn at each run.
static Result<void> durationOf(std::string const& p_where,
                               ConfigNode const& p_node,
                               StoryAction& p_action)
{
    if (p_node.isSequence())
    {
        std::vector<ConfigNode> const& items = p_node.items();
        if (items.size() != 2U)
        {
            return fail(p_where, "a time is a number or [min, max]");
        }
        ROBOTIK_TRY_ASSIGN(p_action.duration,
                           numberOf<Seconds>(p_where, items[0]));
        ROBOTIK_TRY_ASSIGN(p_action.duration_max,
                           numberOf<Seconds>(p_where, items[1]));
        if (p_action.duration_max < p_action.duration)
        {
            return fail(p_where, "[min, max] with max < min");
        }
    }
    else
    {
        ROBOTIK_TRY_ASSIGN(p_action.duration,
                           numberOf<Seconds>(p_where, p_node));
    }
    if (p_action.duration < Seconds(0.0))
    {
        return fail(p_where, "a time is not negative");
    }
    return success();
}

// -----------------------------------------------------------------------------
/// The optional speed and gait of a move.
static Result<void> paceOf(std::string const& p_where,
                           ConfigNode const& p_node,
                           StoryAction& p_action)
{
    if (p_node.has("speed"))
    {
        double speed = 0.0;
        ROBOTIK_TRY_ASSIGN(speed,
                           numberOf(p_where + ", speed", p_node.at("speed")));
        if (!(speed > 0.0))
        {
            return fail(p_where, "speed must be positive");
        }
        p_action.speed = LinearVelocity(speed);
    }
    std::string const gait =
        p_node.text("gait", p_action.gait == Gait::Run ? "run" : "walk");
    if (gait != "walk" && gait != "run")
    {
        return fail(p_where, "gait must be walk or run, not '" + gait + "'");
    }
    p_action.gait = gait == "run" ? Gait::Run : Gait::Walk;
    ROBOTIK_TRY_ASSIGN(p_action.timeout,
                       p_node.quantity("timeout", Seconds(0.0)));
    return success();
}

// -----------------------------------------------------------------------------
/// A name or a list of names (start, stop).
static Result<std::vector<std::string>> namesOf(std::string const& p_where,
                                                ConfigNode const& p_node)
{
    std::vector<std::string> names;
    if (p_node.isScalar())
    {
        names.push_back(p_node.scalar());
    }
    else if (p_node.isSequence())
    {
        for (ConfigNode const& item : p_node.items())
        {
            if (!item.isScalar())
            {
                return fail(p_where, "a list of names is expected");
            }
            names.push_back(item.scalar());
        }
    }
    if (names.empty())
    {
        return fail(p_where, "a name or a list of names is expected");
    }
    return names;
}

/// The behaviors a story may call, and the calls being expanded.
struct Library
{
    /// Name -> the map of the behavior (parameters, actions).
    std::map<std::string, ConfigNode const*, std::less<>> behaviors;
    /// Behaviors being expanded, the outermost first: a loop is an error.
    std::vector<std::string> calls;
};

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

// -----------------------------------------------------------------------------
/// Reads one action: a map with one keyword (walk_to: desk).
static Result<StoryAction> actionOf(std::string const& p_where,
                                    ConfigNode const& p_item,
                                    std::string const& p_event,
                                    std::size_t p_index,
                                    Library& p_library)
{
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
    using Type = StoryAction::Type;

    if (keyword == "walk_to" || keyword == "run_to")
    {
        action.type = Type::WalkTo;
        action.gait = keyword == "run_to" ? Gait::Run : Gait::Walk;
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys(
                { "target", "speed", "gait", "distance", "timeout" }, where));
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, value.at("target")));
            action.targets.push_back(std::move(target));
            ROBOTIK_TRY(paceOf(where, value, action));
            ROBOTIK_TRY_ASSIGN(action.distance,
                               value.quantity("distance", Length(0.0)));
        }
        else
        {
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, value));
            action.targets.push_back(std::move(target));
        }
    }
    else if (keyword == "follow_path")
    {
        action.type = Type::FollowPath;
        ConfigNode const* points = &value;
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys(
                { "points", "loop", "speed", "gait", "timeout" }, where));
            points = &value.at("points");
            ROBOTIK_TRY(paceOf(where, value, action));
            ROBOTIK_TRY_ASSIGN(action.loop, value.flag("loop", false));
        }
        if (!points->isSequence() || points->items().empty())
        {
            return fail(where, "follow_path needs a list of points");
        }
        for (ConfigNode const& point : points->items())
        {
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, point));
            action.targets.push_back(std::move(target));
        }
    }
    else if (keyword == "follow")
    {
        action.type = Type::Follow;
        action.distance = Length(1.0);
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys({ "target",
                                          "distance",
                                          "beside",
                                          "until",
                                          "speed",
                                          "gait",
                                          "timeout" },
                                        where));
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, value.at("target")));
            action.targets.push_back(std::move(target));
            ROBOTIK_TRY_ASSIGN(action.distance,
                               value.quantity("distance", Length(1.0)));
            std::string const beside = value.text("beside");
            if (beside == "left" || beside == "right")
            {
                if (action.targets.back().point)
                {
                    return fail(
                        where, "beside needs an entity as target, not a point");
                }
                action.beside = beside == "left" ? 1 : -1;
            }
            else if (!beside.empty())
            {
                return fail(where,
                            "beside is left or right, not '" + beside + "'");
            }
            action.condition = value.text("until");
            ROBOTIK_TRY(paceOf(where, value, action));
        }
        else
        {
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, value));
            action.targets.push_back(std::move(target));
        }
    }
    else if (keyword == "turn_to")
    {
        action.type = Type::TurnTo;
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys({ "target", "heading" }, where));
            if (value.has("heading") == value.has("target"))
            {
                return fail(
                    where,
                    "turn_to takes a target or a heading (rad), not both");
            }
            if (value.has("heading"))
            {
                double heading = 0.0;
                ROBOTIK_TRY_ASSIGN(heading, value.number("heading", 0.0));
                action.heading = Radians(heading);
            }
            else
            {
                StoryTarget target;
                ROBOTIK_TRY_ASSIGN(target, targetOf(where, value.at("target")));
                action.targets.push_back(std::move(target));
            }
        }
        else
        {
            StoryTarget target;
            ROBOTIK_TRY_ASSIGN(target, targetOf(where, value));
            action.targets.push_back(std::move(target));
        }
    }
    else if (keyword == "wait")
    {
        action.type = Type::Wait;
        ROBOTIK_TRY(durationOf(where, value, action));
    }
    else if (keyword == "wait_until")
    {
        action.type = Type::WaitUntil;
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys({ "condition", "timeout" }, where));
            action.condition = value.text("condition");
            ROBOTIK_TRY_ASSIGN(action.timeout,
                               value.quantity("timeout", Seconds(0.0)));
        }
        else if (value.isScalar())
        {
            action.condition = value.scalar();
        }
        if (action.condition.empty())
        {
            return fail(where, "wait_until needs a condition, e.g. (> time 5)");
        }
    }
    else if (keyword == "say")
    {
        action.type = Type::Say;
        if (value.isMap())
        {
            ROBOTIK_TRY(
                value.checkKeys({ "id", "text", "to", "duration" }, where));
            action.name = value.text("id");
            action.text = value.text("text");
            action.to = value.text("to");
            ROBOTIK_TRY_ASSIGN(action.duration,
                               value.quantity("duration", Seconds(0.0)));
        }
        else if (value.isScalar())
        {
            action.text = value.scalar();
        }
        if (action.text.empty())
        {
            return fail(where, "say needs a text");
        }
        if (action.name.empty())
        {
            action.name = p_event + "_" + std::to_string(p_index + 1U);
        }
    }
    else if (keyword == "play")
    {
        action.type = Type::Play;
        if (value.isMap())
        {
            ROBOTIK_TRY(value.checkKeys({ "clip", "duration", "loop" }, where));
            action.name = value.text("clip");
            ROBOTIK_TRY_ASSIGN(action.duration,
                               value.quantity("duration", Seconds(0.0)));
            ROBOTIK_TRY_ASSIGN(action.loop, value.flag("loop", false));
        }
        else if (value.isScalar())
        {
            action.name = value.scalar();
        }
        if (action.name.empty())
        {
            return fail(where, "play needs a clip role, e.g. 'play: wave'");
        }
    }
    else if (keyword == "expression")
    {
        action.type = Type::Expression;
        action.value = 1.0;
        if (value.isMap())
        {
            ROBOTIK_TRY(
                value.checkKeys({ "name", "weight", "duration" }, where));
            action.name = value.text("name");
            ROBOTIK_TRY_ASSIGN(action.value, value.number("weight", 1.0));
            ROBOTIK_TRY_ASSIGN(action.duration,
                               value.quantity("duration", Seconds(0.0)));
        }
        else if (value.isScalar())
        {
            action.name = value.scalar();
        }
        if (action.name.empty() || action.value < 0.0 || action.value > 1.0)
        {
            return fail(where,
                        "expression needs a name and a weight in [0, 1]");
        }
    }
    else if (keyword == "teleport")
    {
        action.type = Type::Teleport;
        if (!value.isMap())
        {
            return fail(
                where,
                "teleport takes { position: [x, y, z], rpy: [r, p, y] }");
        }
        ROBOTIK_TRY_ASSIGN(action.pose, value.asPose());
        ROBOTIK_TRY(
            value.checkKeys({ "position", "rpy", "quaternion" }, where));
    }
    else if (keyword == "show" || keyword == "hide")
    {
        action.type = Type::Show;
        bool shown = true;
        ROBOTIK_TRY_ASSIGN(shown, booleanOf(where, value));
        action.value = (shown == (keyword == "show")) ? 1.0 : 0.0;
    }
    else if (keyword == "set" || keyword == "add")
    {
        action.type = keyword == "set" ? Type::Set : Type::Add;
        if (!value.isMap() || value.entries().size() != 1U)
        {
            return fail(where,
                        keyword + " takes one variable: { name: value }");
        }
        action.name = value.entries().front().first;
        ROBOTIK_TRY_ASSIGN(action.value,
                           numberOf(where, value.entries().front().second));
    }
    else if (keyword == "start" || keyword == "stop")
    {
        action.type = keyword == "start" ? Type::Start : Type::Stop;
        ROBOTIK_TRY_ASSIGN(action.events, namesOf(where, value));
    }
    else if (keyword == "choose")
    {
        action.type = Type::Choose;
        if (!value.isSequence() || value.items().empty())
        {
            return fail(where, "choose takes a list of { weight, actions }");
        }
        for (std::size_t i = 0; i < value.items().size(); ++i)
        {
            ConfigNode const& item = value.items()[i];
            std::string const branch_where =
                where + ", branch " + std::to_string(i + 1U);
            ROBOTIK_TRY(item.checkKeys({ "weight", "actions" }, branch_where));
            StoryBranch branch;
            ROBOTIK_TRY_ASSIGN(branch.weight, item.number("weight", 1.0));
            if (!(branch.weight > 0.0))
            {
                return fail(branch_where, "weight must be positive");
            }
            ROBOTIK_TRY_ASSIGN(
                branch.actions,
                actionsOf(
                    branch_where, item.at("actions"), p_event, p_library));
            action.branches.push_back(std::move(branch));
        }
    }
    else if (keyword == "parallel" || keyword == "race")
    {
        // Each branch is one action, or a list of actions played in order.
        action.type = keyword == "parallel" ? Type::Parallel : Type::Race;
        if (!value.isSequence() || value.items().size() < 2U)
        {
            return fail(where,
                        keyword + " takes a list of two branches at least");
        }
        for (std::size_t i = 0; i < value.items().size(); ++i)
        {
            ConfigNode const& item = value.items()[i];
            std::string const branch_where =
                where + ", branch " + std::to_string(i + 1U);
            StoryBranch branch;
            if (item.isSequence())
            {
                ROBOTIK_TRY_ASSIGN(
                    branch.actions,
                    actionsOf(branch_where, item, p_event, p_library));
            }
            else
            {
                ROBOTIK_TRY(appendActions(branch_where,
                                          item,
                                          p_event,
                                          0U,
                                          p_library,
                                          branch.actions));
            }
            action.branches.push_back(std::move(branch));
        }
    }
    else
    {
        // Added by a scenario logic, or unknown: the mission tells when it
        // is built, once the logic added its actions.
        action.type = Type::Custom;
        action.keyword = keyword;
        action.options = value;
    }
    if (action.timeout < Seconds(0.0) || action.distance < Length(0.0))
    {
        return fail(where, "timeout and distance are not negative");
    }
    return action;
}

// -----------------------------------------------------------------------------
/// Copy @p_node and replace each @c ${name} with its argument. If a value
/// contains only @c ${name}, the argument can be any node, including a list. A
/// replacement inside longer text must be a single value.
static Result<ConfigNode>
substituted(std::string const& p_where,
            ConfigNode const& p_node,
            std::map<std::string, ConfigNode, std::less<>> const& p_args)
{
    if (p_node.isMap())
    {
        ConfigNode copy;
        for (auto const& [key, value] : p_node.entries())
        {
            ConfigNode inner;
            ROBOTIK_TRY_ASSIGN(inner, substituted(p_where, value, p_args));
            copy.put(key, std::move(inner));
        }
        return copy;
    }
    if (p_node.isSequence())
    {
        ConfigNode copy;
        for (ConfigNode const& item : p_node.items())
        {
            ConfigNode inner;
            ROBOTIK_TRY_ASSIGN(inner, substituted(p_where, item, p_args));
            copy.push(std::move(inner));
        }
        return copy;
    }
    std::string const& text = p_node.scalar();
    if (!p_node.isScalar() || text.find("${") == std::string::npos)
    {
        return p_node;
    }
    std::string result;
    std::size_t at = 0U;
    while (at < text.size())
    {
        std::size_t const open = text.find("${", at);
        if (open == std::string::npos)
        {
            result += text.substr(at);
            break;
        }
        std::size_t const close = text.find('}', open);
        if (close == std::string::npos)
        {
            return fail(p_where, "'${' without '}' in '" + text + "'");
        }
        std::string const name = text.substr(open + 2U, close - open - 2U);
        auto const found = p_args.find(name);
        if (found == p_args.end())
        {
            return fail(p_where,
                        "'${" + name + "}' is no parameter of the behavior");
        }
        if (open == 0U && close + 1U == text.size())
        {
            return found->second; // the whole argument, of any shape
        }
        if (!found->second.isScalar())
        {
            return fail(p_where,
                        "'${" + name +
                            "}' is inside a text: its argument must be a text "
                            "or a number");
        }
        result += text.substr(at, open - at) + found->second.scalar();
        at = close + 1U;
    }
    return ConfigNode(result);
}

// -----------------------------------------------------------------------------
/// Expands a @c call: the actions of the behavior, with its arguments.
static Result<void> callOf(std::string const& p_where,
                           ConfigNode const& p_value,
                           std::string const& p_event,
                           std::size_t p_index,
                           Library& p_library,
                           std::vector<StoryAction>& p_actions)
{
    std::string name;
    ConfigNode const* args = nullptr;
    std::string const label =
        "action " + std::to_string(p_index + 1U) + " (call)";
    if (p_value.isMap())
    {
        ROBOTIK_TRY(
            p_value.checkKeys({ "behavior", "args" }, p_where + ", " + label));
        name = p_value.text("behavior");
        args = &p_value.at("args");
    }
    else if (p_value.isScalar())
    {
        name = p_value.scalar();
    }
    std::string const named =
        "action " + std::to_string(p_index + 1U) + " (call " + name + ")";
    std::string const where = p_where + ", " + named;
    auto const found = p_library.behaviors.find(name);
    if (found == p_library.behaviors.end())
    {
        std::string known;
        for (auto const& [behavior, node] : p_library.behaviors)
        {
            known += (known.empty() ? "" : ", ") + behavior;
        }
        return fail(where,
                    "no behavior '" + name + "' (known: " +
                        (known.empty() ? std::string("none") : known) + ")");
    }
    if (std::ranges::find(p_library.calls, name) != p_library.calls.end())
    {
        std::string loop;
        for (std::string const& call : p_library.calls)
        {
            loop += call + " -> ";
        }
        return fail(where,
                    "a behavior that calls itself (" + loop + name + ")");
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
    if (args != nullptr)
    {
        for (auto const& [key, value] : args->entries())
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
    ConfigNode actions;
    ROBOTIK_TRY_ASSIGN(actions,
                       substituted(where, definition.at("actions"), values));
    p_library.calls.push_back(name);
    std::vector<StoryAction> inner;
    ROBOTIK_TRY_ASSIGN(inner, actionsOf(where, actions, p_event, p_library));
    p_library.calls.pop_back();
    for (StoryAction& action : inner)
    {
        action.where = named + ", " + action.where;
        p_actions.push_back(std::move(action));
    }
    return success();
}

// -----------------------------------------------------------------------------
/// Reads one item of a list of actions: one action, or the actions of a
/// @c call.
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
    StoryAction action;
    ROBOTIK_TRY_ASSIGN(action,
                       actionOf(p_where, p_item, p_event, p_index, p_library));
    p_actions.push_back(std::move(action));
    return success();
}

// -----------------------------------------------------------------------------
/// Reads a list of actions.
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
/// Reads one event.
static Result<StoryEvent>
eventOf(ConfigNode const& p_node, std::size_t p_index, Library& p_library)
{
    StoryEvent event;
    event.id = p_node.text("id");
    std::string const where =
        "story, event '" +
        (event.id.empty() ? std::to_string(p_index + 1U) : event.id) + "'";
    ROBOTIK_TRY(p_node.checkKeys({ "id",
                                   "actor",
                                   "start",
                                   "after",
                                   "delay",
                                   "repeat",
                                   "interrupt",
                                   "stop_when",
                                   "actions" },
                                 where));
    if (event.id.empty() || event.id.find_first_of(" ().") != std::string::npos)
    {
        return fail(where, "every event needs an id without space, '(' or '.'");
    }
    event.actor = p_node.text("actor");
    event.start = p_node.text("start");
    event.stop_when = p_node.text("stop_when");
    if (p_node.has("after"))
    {
        ROBOTIK_TRY_ASSIGN(event.after,
                           namesOf(where + ", after", p_node.at("after")));
    }
    ROBOTIK_TRY_ASSIGN(event.delay, p_node.quantity("delay", Seconds(0.0)));
    if (event.delay < Seconds(0.0))
    {
        return fail(where, "delay is not negative");
    }
    if (p_node.text("repeat") == "forever")
    {
        event.repeat = 0U;
    }
    else
    {
        Result<std::uint32_t> repeat = p_node.count("repeat", 1U);
        if (!repeat || repeat.value() < 1U)
        {
            return fail(where,
                        "repeat is a whole count of 1 at least, or forever");
        }
        event.repeat = repeat.value();
    }
    ROBOTIK_TRY_ASSIGN(event.interrupt, p_node.flag("interrupt", false));
    ROBOTIK_TRY_ASSIGN(
        event.actions,
        actionsOf(where, p_node.at("actions"), event.id, p_library));
    return event;
}

// -----------------------------------------------------------------------------
/// Adds the places, variables and behaviors of one story map (a scenario,
/// or an imported file) to the story and the library.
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
            ROBOTIK_TRY(value.checkKeys({ "of", "at" }, where));
            place.of = value.text("of");
            if (place.of.empty())
            {
                return fail(where, "'of' names the entity the place follows");
            }
            if (value.has("at"))
            {
                ROBOTIK_TRY_ASSIGN(place.point,
                                   pointOf(where + ", at", value.at("at")));
            }
        }
        else
        {
            ROBOTIK_TRY_ASSIGN(place.point, pointOf(where, value));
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
        double number = 0.0;
        ROBOTIK_TRY_ASSIGN(
            number, numberOf(p_where + ", variable '" + name + "'", value));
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
        ROBOTIK_TRY(value.checkKeys({ "parameters", "actions" }, where));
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
        ROBOTIK_TRY(
            shared.checkKeys({ "places", "variables", "behaviors" }, where));
        ROBOTIK_TRY(readShared(where, shared, story, library));
    }
    if (p_node.isNull())
    {
        return story;
    }
    ROBOTIK_TRY(p_node.checkKeys(
        { "imports", "places", "variables", "behaviors", "events" }, "story"));
    ROBOTIK_TRY(readShared("story", p_node, story, library));
    ConfigNode const& events = p_node.at("events");
    if (!events.isNull() && !events.isSequence())
    {
        return failure("story.events must be a list");
    }
    for (std::size_t i = 0; i < events.items().size(); ++i)
    {
        StoryEvent event;
        ROBOTIK_TRY_ASSIGN(event, eventOf(events.items()[i], i, library));
        story.events.push_back(std::move(event));
    }
    return story;
}

} // namespace robotik
