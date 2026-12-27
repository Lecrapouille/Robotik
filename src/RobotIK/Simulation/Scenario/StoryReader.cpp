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
//! The message of a reader, with where it happened.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// -----------------------------------------------------------------------------
//! Read one value as a number, or return an error message.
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
//! Read one value as true or false, or return an error message.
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
//! A list of numbers [x, y] or [x, y, z].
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
//! A target: a name (place, entity, entity.frame) or a point.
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
//! A time: a number, or [min, max] drawn at each run.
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
//! The optional speed and gait of a move.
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
//! A name or a list of names (start, stop).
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

// -----------------------------------------------------------------------------
//! @c tells: of a @c say, a map slot -> text value; null: nothing told.
static Result<std::map<std::string, std::string, std::less<>>>
readTells(ConfigNode const& p_node, std::string const& p_where)
{
    std::map<std::string, std::string, std::less<>> tells;
    if (p_node.isNull())
    {
        return tells;
    }
    if (!p_node.isMap())
    {
        return fail(p_where, "tells: a map slot: value is expected");
    }
    for (auto const& [slot, value] : p_node.entries())
    {
        if (!value.isScalar())
        {
            return fail(p_where,
                        "tells: the value of '" + slot + "' must be a text");
        }
        tells.emplace(slot, value.scalar());
    }
    return tells;
}

// -----------------------------------------------------------------------------
//! @c text: of a @c say: one text, or @c { one_of: [texts] } drawn at each
//! run of the action.
static Result<void> readText(ConfigNode const& p_node,
                             std::string const& p_where,
                             StoryAction& p_action)
{
    if (p_node.isScalar())
    {
        p_action.text = p_node.scalar();
        return success();
    }
    if (p_node.isNull())
    {
        return success();
    }
    ROBOTIK_TRY(p_node.checkKeys({ "one_of" }, p_where + ", text"));
    for (ConfigNode const& item : p_node.at("one_of").items())
    {
        if (!item.isScalar() || item.scalar().empty())
        {
            return fail(p_where, "text: one_of takes a list of texts");
        }
        p_action.texts.push_back(item.scalar());
    }
    if (p_action.texts.empty())
    {
        return fail(p_where, "text: one_of takes a list of texts");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @c asks: of a @c say, a slot or a list of slots; null: nothing asked.
static Result<std::vector<std::string>> readAsks(ConfigNode const& p_node,
                                                 std::string const& p_where)
{
    if (p_node.isNull())
    {
        return std::vector<std::string>{};
    }
    return namesOf(p_where + ", asks", p_node);
}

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
        std::string known;
        for (auto const& [name, value] : actor->second.entries())
        {
            known += (known.empty() ? "" : ", ") + name;
        }
        return failure("'${" + std::string(p_name) + "}': the actor '" +
                       p_library.actor + "' does not know '" + key +
                       "' (it knows: " + known + ")");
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
//! One action being read: what the file wrote, and the action it fills.
// ****************************************************************************
struct ActionReader
{
    std::string const& keyword; //!< "walk_to".
    ConfigNode const& value;    //!< What stands under the keyword.
    std::string const& where;   //!< For the messages.
    std::string const& event;   //!< Id of the event.
    std::size_t index;          //!< Place of the action in its list.
    Library& library;           //!< To expand the branches.
    StoryAction& action;        //!< Filled.
};

// -----------------------------------------------------------------------------
//! Adds a target: @c desk, @c [x, y] or the key @c target: of a map.
static Result<void> addTarget(ActionReader const& p_reader,
                              ConfigNode const& p_node)
{
    StoryTarget target;
    ROBOTIK_TRY_ASSIGN(target, targetOf(p_reader.where, p_node));
    p_reader.action.targets.push_back(std::move(target));
    return success();
}

// -----------------------------------------------------------------------------
//! @c walk_to, @c run_to: a target, or a map with its pace.
static Result<void> readWalkTo(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::WalkTo;
    action.gait = keyword == "run_to" ? Gait::Run : Gait::Walk;
    if (!value.isMap())
    {
        return addTarget(p_reader, value);
    }
    ROBOTIK_TRY(value.checkKeys(
        { "target", "speed", "gait", "distance", "timeout" }, where));
    ROBOTIK_TRY(addTarget(p_reader, value.at("target")));
    ROBOTIK_TRY(paceOf(where, value, action));
    ROBOTIK_TRY_ASSIGN(action.distance,
                       value.quantity("distance", Length(0.0)));
    return success();
}

// -----------------------------------------------------------------------------
//! @c follow_path: a list of points, or a map with its pace.
static Result<void> readFollowPath(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::FollowPath;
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
        ROBOTIK_TRY(addTarget(p_reader, point));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @c beside: of a @c follow: the side of the target where the actor walks.
static Result<void> readBeside(ActionReader const& p_reader)
{
    std::string const beside = p_reader.value.text("beside");
    if (beside.empty())
    {
        return success();
    }
    if (beside != "left" && beside != "right")
    {
        return fail(p_reader.where,
                    "beside is left or right, not '" + beside + "'");
    }
    if (p_reader.action.targets.back().point)
    {
        return fail(p_reader.where,
                    "beside needs an entity as target, not a point");
    }
    p_reader.action.beside = beside == "left" ? 1 : -1;
    return success();
}

// -----------------------------------------------------------------------------
//! @c follow: a target, or a map with the distance to keep.
static Result<void> readFollow(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::Follow;
    action.distance = Length(1.0);
    if (!value.isMap())
    {
        return addTarget(p_reader, value);
    }
    ROBOTIK_TRY(value.checkKeys(
        { "target", "distance", "beside", "until", "speed", "gait", "timeout" },
        where));
    ROBOTIK_TRY(addTarget(p_reader, value.at("target")));
    ROBOTIK_TRY_ASSIGN(action.distance,
                       value.quantity("distance", Length(1.0)));
    ROBOTIK_TRY(readBeside(p_reader));
    action.condition = value.text("until");
    return paceOf(where, value, action);
}

// -----------------------------------------------------------------------------
//! @c turn_to: a target, or a map with a target or a heading.
static Result<void> readTurnTo(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::TurnTo;
    if (!value.isMap())
    {
        return addTarget(p_reader, value);
    }
    ROBOTIK_TRY(value.checkKeys({ "target", "heading" }, where));
    if (value.has("heading") == value.has("target"))
    {
        return fail(where,
                    "turn_to takes a target or a heading (rad), not both");
    }
    if (value.has("target"))
    {
        return addTarget(p_reader, value.at("target"));
    }
    double heading = 0.0;
    ROBOTIK_TRY_ASSIGN(heading, value.number("heading", 0.0));
    action.heading = Radians(heading);
    return success();
}

// -----------------------------------------------------------------------------
//! @c wait: a time, or two between which it is drawn.
static Result<void> readWait(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Wait;
    return durationOf(p_reader.where, p_reader.value, p_reader.action);
}

// -----------------------------------------------------------------------------
//! @c wait_until: a condition, or a map with a timeout.
static Result<void> readWaitUntil(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::WaitUntil;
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
    return action.condition.empty()
               ? fail(where, "wait_until needs a condition, e.g. (> time 5)")
               : success();
}

// -----------------------------------------------------------------------------
//! @c say: a text, or a map with whom it is for and what it tells.
static Result<void> readSay(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::Say;
    if (value.isMap())
    {
        ROBOTIK_TRY(value.checkKeys(
            { "id", "text", "to", "duration", "tells", "asks" }, where));
        action.name = value.text("id");
        ROBOTIK_TRY(readText(value.at("text"), where, action));
        action.to = value.text("to");
        ROBOTIK_TRY_ASSIGN(action.tells, readTells(value.at("tells"), where));
        ROBOTIK_TRY_ASSIGN(action.asks, readAsks(value.at("asks"), where));
        ROBOTIK_TRY_ASSIGN(action.duration,
                           value.quantity("duration", Seconds(0.0)));
    }
    else if (value.isScalar())
    {
        action.text = value.scalar();
    }
    if (action.text.empty() && action.texts.empty())
    {
        return fail(where, "say needs a text");
    }
    if (action.name.empty())
    {
        action.name = event + "_" + std::to_string(index + 1U);
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @c play: the role of a clip, or a map with its duration.
static Result<void> readPlay(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::Play;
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
    return action.name.empty()
               ? fail(where, "play needs a clip role, e.g. 'play: wave'")
               : success();
}

// -----------------------------------------------------------------------------
//! @c expression: a name, or a map with its weight.
static Result<void> readExpression(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::Expression;
    action.value = 1.0;
    if (value.isMap())
    {
        ROBOTIK_TRY(value.checkKeys({ "name", "weight", "duration" }, where));
        action.name = value.text("name");
        ROBOTIK_TRY_ASSIGN(action.value, value.number("weight", 1.0));
        ROBOTIK_TRY_ASSIGN(action.duration,
                           value.quantity("duration", Seconds(0.0)));
    }
    else if (value.isScalar())
    {
        action.name = value.scalar();
    }
    return action.name.empty() || action.value < 0.0 || action.value > 1.0
               ? fail(where, "expression needs a name and a weight in [0, 1]")
               : success();
}

// -----------------------------------------------------------------------------
//! @c teleport: a pose.
static Result<void> readTeleport(ActionReader const& p_reader)
{
    ConfigNode const& value = p_reader.value;
    p_reader.action.type = StoryAction::Type::Teleport;
    if (!value.isMap())
    {
        return fail(p_reader.where,
                    "teleport takes { position: [x, y, z], rpy: [r, p, y] }");
    }
    ROBOTIK_TRY_ASSIGN(p_reader.action.pose, value.asPose());
    return value.checkKeys({ "position", "rpy", "quaternion" }, p_reader.where);
}

// -----------------------------------------------------------------------------
//! @c show, @c hide: true or false.
static Result<void> readShow(ActionReader const& p_reader)
{
    p_reader.action.type = StoryAction::Type::Show;
    bool shown = true;
    ROBOTIK_TRY_ASSIGN(shown, booleanOf(p_reader.where, p_reader.value));
    p_reader.action.value = shown == (p_reader.keyword == "show") ? 1.0 : 0.0;
    return success();
}

// -----------------------------------------------------------------------------
//! @c set, @c add: one variable and its value.
static Result<void> readVariable(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type =
        keyword == "set" ? StoryAction::Type::Set : StoryAction::Type::Add;
    if (!value.isMap() || value.entries().size() != 1U)
    {
        return fail(where, keyword + " takes one variable: { name: value }");
    }
    auto const& [name, amount] = value.entries().front();
    action.name = name;
    ROBOTIK_TRY_ASSIGN(action.value, numberOf(where, amount));
    return success();
}

// -----------------------------------------------------------------------------
//! @c start, @c stop: the events.
static Result<void> readEvents(ActionReader const& p_reader)
{
    p_reader.action.type = p_reader.keyword == "start"
                               ? StoryAction::Type::Start
                               : StoryAction::Type::Stop;
    ROBOTIK_TRY_ASSIGN(p_reader.action.events,
                       namesOf(p_reader.where, p_reader.value));
    return success();
}

// -----------------------------------------------------------------------------
//! @c choose: branches, each with its weight.
static Result<void> readChoose(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = StoryAction::Type::Choose;
    if (!value.isSequence() || value.items().empty())
    {
        return fail(where, "choose takes a list of { weight, actions }");
    }
    for (ConfigNode const& item : value.items())
    {
        std::string const branch_where =
            where + ", branch " + std::to_string(action.branches.size() + 1U);
        ROBOTIK_TRY(item.checkKeys({ "weight", "actions" }, branch_where));
        StoryBranch branch;
        ROBOTIK_TRY_ASSIGN(branch.weight, item.number("weight", 1.0));
        if (!(branch.weight > 0.0))
        {
            return fail(branch_where, "weight must be positive");
        }
        ROBOTIK_TRY_ASSIGN(
            branch.actions,
            actionsOf(branch_where, item.at("actions"), event, library));
        action.branches.push_back(std::move(branch));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! @c parallel, @c race: branches played together. Each one is one action, or
//! a list of actions played in order.
static Result<void> readTogether(ActionReader const& p_reader)
{
    auto const& [keyword, value, where, event, index, library, action] =
        p_reader;
    action.type = keyword == "parallel" ? StoryAction::Type::Parallel
                                        : StoryAction::Type::Race;
    if (!value.isSequence() || value.items().size() < 2U)
    {
        return fail(where, keyword + " takes a list of two branches at least");
    }
    for (ConfigNode const& item : value.items())
    {
        std::string const branch_where =
            where + ", branch " + std::to_string(action.branches.size() + 1U);
        StoryBranch branch;
        if (item.isSequence())
        {
            ROBOTIK_TRY_ASSIGN(branch.actions,
                               actionsOf(branch_where, item, event, library));
        }
        else
        {
            ROBOTIK_TRY(appendActions(
                branch_where, item, event, 0U, library, branch.actions));
        }
        action.branches.push_back(std::move(branch));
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
        { "choose", readChoose },
        { "parallel", readTogether },
        { "race", readTogether },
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
    ROBOTIK_TRY(
        read({ keyword, value, where, p_event, p_index, p_library, action }));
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
    if (!copy)
    {
        return fail(p_where, copy.error());
    }
    return copy;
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
    ROBOTIK_TRY_ASSIGN(
        actions,
        substituted(where, definition.at("actions"), values, p_library));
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
    StoryAction action;
    ROBOTIK_TRY_ASSIGN(action,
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
        { "imports", "places", "variables", "behaviors", "actors", "events" },
        "story"));
    ROBOTIK_TRY(readShared("story", p_node, story, library));
    for (auto const& [id, actor] : p_node.at("actors").entries())
    {
        std::string const where = "story, actor '" + id + "'";
        ROBOTIK_TRY(actor.checkKeys({ "knows" }, where));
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
        Result<std::vector<ConfigNode>> copies =
            expandForEach(events.items()[i]);
        if (!copies)
        {
            return fail("story, event " + std::to_string(i + 1U),
                        copies.error());
        }
        for (ConfigNode const& copy : copies.value())
        {
            library.actor = copy.text("actor");
            Result<ConfigNode> known =
                substitute(copy,
                           [&library](std::string_view p_name)
                           { return knowsOf(library, p_name); });
            if (!known)
            {
                return fail("story, event '" + copy.text("id") + "'",
                            known.error());
            }
            StoryEvent event;
            ROBOTIK_TRY_ASSIGN(event, eventOf(known.value(), index, library));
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
