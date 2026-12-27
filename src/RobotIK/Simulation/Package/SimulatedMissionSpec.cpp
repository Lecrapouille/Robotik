// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/SimulatedMissionSpec.hpp"

#include "RobotIK/Common/Text.hpp"

#include <algorithm>
#include <optional>
#include <set>
#include <span>
#include <string>

namespace robotik
{

// ----------------------------------------------------------------------------
//! The actions of some events, and those of their branches at any depth.
static std::vector<StoryAction const*>
actionsOf(std::span<StoryEvent const> p_events)
{
    std::vector<StoryAction const*> actions;
    auto const add = [&actions](std::vector<StoryAction> const& p_actions)
    {
        for (StoryAction const& action : p_actions)
        {
            actions.push_back(&action);
        }
    };
    for (StoryEvent const& event : p_events)
    {
        add(event.actions);
    }
    for (std::size_t i = 0; i < actions.size(); ++i)
    {
        for (StoryBranch const& branch : actions[i]->branches)
        {
            add(branch.actions);
        }
    }
    return actions;
}

// ----------------------------------------------------------------------------
//! The events a @c start action names, in any branch: they may start
//! without waiting for their @c after.
static std::set<std::string, std::less<>> forcedEvents(StorySpec const& p_story)
{
    std::set<std::string, std::less<>> forced;
    for (StoryAction const* action : actionsOf(p_story.events))
    {
        if (action->type == StoryAction::Type::Start)
        {
            forced.insert(action->events.begin(), action->events.end());
        }
    }
    return forced;
}

// -----------------------------------------------------------------------------
//! Follows the @c after links from @p_path.back(); true when they come back
//! to @p_path.front(). An event in @p_forced breaks the loop: a @c start
//! action may start it without its @c after.
static bool loopsBack(StorySpec const& p_story,
                      std::set<std::string, std::less<>> const& p_forced,
                      std::vector<std::string>& p_path,
                      std::set<std::string, std::less<>>& p_seen)
{
    auto const event =
        std::ranges::find(p_story.events, p_path.back(), &StoryEvent::id);
    if (event == p_story.events.end() || p_forced.contains(event->id))
    {
        return false;
    }
    for (std::string const& id : event->after)
    {
        if (id == p_path.front())
        {
            p_path.push_back(id);
            return true;
        }
        if (!p_seen.insert(id).second)
        {
            continue;
        }
        p_path.push_back(id);
        if (loopsBack(p_story, p_forced, p_path, p_seen))
        {
            return true;
        }
        p_path.pop_back();
    }
    return false;
}

// -----------------------------------------------------------------------------
//! A loop of @c after links through @p_event, that nothing can start
//! ("a -> b -> a"), or nothing. Such events wait for each other forever.
static std::optional<std::string> afterLoop(StorySpec const& p_story,
                                            StoryEvent const& p_event)
{
    std::set<std::string, std::less<>> const forced = forcedEvents(p_story);
    std::vector<std::string> path{ p_event.id };
    std::set<std::string, std::less<>> seen{ p_event.id };
    if (!loopsBack(p_story, forced, path, seen))
    {
        return std::nullopt;
    }
    return joined(path, " -> ");
}

// -----------------------------------------------------------------------------
//! True for an action of a body: it needs the actor of its event.
static bool needsActor(StoryAction::Type p_type)
{
    using Type = StoryAction::Type;
    switch (p_type)
    {
        case Type::WalkTo:
        case Type::FollowPath:
        case Type::Follow:
        case Type::TurnTo:
        case Type::Say:
        case Type::Play:
        case Type::Expression:
        case Type::Teleport:
        case Type::Show:
            return true;
        default:
            return false;
    }
}

// -----------------------------------------------------------------------------
//! An action names places, entities, events and variables that exist.
static Result<void> validateAction(CellDesc const& p_world,
                                   StorySpec const& p_story,
                                   StoryAction const& p_action,
                                   bool p_has_actor)
{
    if (needsActor(p_action.type) && !p_has_actor)
    {
        return failure("this action needs the 'actor:' of the event");
    }
    for (StoryTarget const& target : p_action.targets)
    {
        // person.head: the entity, then one of its points.
        std::string const id =
            target.reference.substr(0, target.reference.find('.'));
        if (!target.point && !p_story.places.contains(target.reference) &&
            findEntity(p_world, id) == nullptr)
        {
            return failure("'" + target.reference + "' is no place nor entity");
        }
    }
    for (std::string const& id : p_action.events)
    {
        if (std::ranges::find(p_story.events, id, &StoryEvent::id) ==
            p_story.events.end())
        {
            return failure("no event '" + id + "'");
        }
    }
    bool const writes = p_action.type == StoryAction::Type::Set ||
                        p_action.type == StoryAction::Type::Add;
    if (writes && !p_story.variables.contains(p_action.name))
    {
        return failure("variable '" + p_action.name +
                       "' is not declared in story.variables");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! An event names an actor and events that exist, and it can start.
static Result<void> validateEvent(CellDesc const& p_world,
                                  StorySpec const& p_story,
                                  StoryEvent const& p_event)
{
    if (!p_event.actor.empty())
    {
        EntityDesc const* actor = findEntity(p_world, p_event.actor);
        if (actor == nullptr || actor->type != EntityDesc::Type::Actor)
        {
            return failure("actor '" + p_event.actor +
                           "' is no entity of type actor");
        }
    }
    for (std::string const& id : p_event.after)
    {
        if (id == p_event.id ||
            std::ranges::find(p_story.events, id, &StoryEvent::id) ==
                p_story.events.end())
        {
            return failure("after '" + id + "': no other event of that id");
        }
    }
    if (std::optional<std::string> const loop = afterLoop(p_story, p_event))
    {
        return failure("after: a loop that never starts (" + *loop + ")");
    }
    for (StoryAction const* action : actionsOf(std::span(&p_event, 1U)))
    {
        ROBOTIK_TRY(within(
            action->where,
            validateAction(p_world, p_story, *action, !p_event.actor.empty())));
    }
    return success();
}

// -----------------------------------------------------------------------------
//! The story names events, actors and targets that exist.
static Result<void> validateStory(CellDesc const& p_world,
                                  StorySpec const& p_story)
{
    for (auto const& [name, place] : p_story.places)
    {
        if (!place.of.empty() && findEntity(p_world, place.of) == nullptr)
        {
            return failure("story, place '" + name + "': 'of: " + place.of +
                           "' is no entity of the world");
        }
    }
    std::set<std::string, std::less<>> ids;
    for (StoryEvent const& event : p_story.events)
    {
        if (event.id.empty() || !ids.insert(event.id).second)
        {
            return failure("story: every event needs an id, unique: '" +
                           event.id + "'");
        }
    }
    for (StoryEvent const& event : p_story.events)
    {
        ROBOTIK_TRY(within("story, event '" + event.id + "'",
                           validateEvent(p_world, p_story, event)));
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> validate(CellDesc const& p_cell,
                      SimulatedMissionSpec const& p_mission)
{
    ROBOTIK_TRY(validate(p_cell));
    ROBOTIK_TRY(validatePhysics(p_cell));
    ROBOTIK_TRY(validateStory(p_cell, p_mission.story));
    return success();
}

} // namespace robotik
