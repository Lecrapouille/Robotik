// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/MissionSpec.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
ConditionQuery inputQuery(InputValues const& p_inputs)
{
    InputValues const* inputs = &p_inputs;
    return ConditionQuery{
        "input",
        1U,
        2U,
        [inputs](
            std::vector<std::string> const& p_args) -> std::optional<double>
        {
            auto const found = inputs->find(p_args[0]);
            if (found == inputs->end())
            {
                std::string known;
                for (auto const& [name, value] : *inputs)
                {
                    known += (known.empty() ? "" : ", ") + name;
                }
                throw std::invalid_argument(
                    "the scenario has no input '" + p_args[0] + "' (known: " +
                    (known.empty() ? std::string("none") : known) + ")");
            }
            InputValue const& input = found->second;
            if (p_args.size() == 2U)
            {
                if (std::ranges::find(input.choices, p_args[1]) ==
                    input.choices.end())
                {
                    throw std::invalid_argument(
                        "input '" + p_args[0] + "' cannot be '" + p_args[1] +
                        "': it is no value of its one_of");
                }
                return input.text == p_args[1] ? 1.0 : 0.0;
            }
            if (!input.number)
            {
                throw std::invalid_argument("input '" + p_args[0] +
                                            "' is a text: write (input " +
                                            p_args[0] + " value)");
            }
            return *input.number;
        }
    };
}

// -----------------------------------------------------------------------------
/// A description error prefixed with the place it was found.
static Failure fail(std::string const& p_where, std::string const& p_what)
{
    return failure(p_where + ": " + p_what);
}

// ----------------------------------------------------------------------------
PerceptionFidelity fidelityOf(PerceptionSpec const& p_perception,
                              std::string_view p_id,
                              bool p_blind)
{
    auto const found = p_perception.overrides.find(p_id);
    PerceptionFidelity const level =
        found == p_perception.overrides.end() ? p_perception.fidelity : found->second;
    return level == PerceptionFidelity::Sensed && p_blind ? p_perception.blind : level;
}

// ----------------------------------------------------------------------------
/// The events a @c start action names, in any branch: they may start
/// without waiting for their @c after.
static std::set<std::string, std::less<>> forcedEvents(StorySpec const& p_story)
{
    std::set<std::string, std::less<>> forced;
    std::vector<StoryAction const*> actions;
    for (StoryEvent const& event : p_story.events)
    {
        for (StoryAction const& action : event.actions)
        {
            actions.push_back(&action);
        }
    }
    for (std::size_t i = 0; i < actions.size(); ++i)
    {
        for (StoryBranch const& branch : actions[i]->branches)
        {
            for (StoryAction const& inner : branch.actions)
            {
                actions.push_back(&inner);
            }
        }
        if (actions[i]->type == StoryAction::Type::Start)
        {
            forced.insert(actions[i]->events.begin(), actions[i]->events.end());
        }
    }
    return forced;
}

// -----------------------------------------------------------------------------
/// Follows the @c after links from @p_path.back(); true when they come back
/// to @p_path.front(). An event in @p_forced breaks the loop: a @c start
/// action may start it without its @c after.
static bool loopsBack(StorySpec const& p_story,
                      std::set<std::string, std::less<>> const& p_forced,
                      std::vector<std::string>& p_path,
                      std::set<std::string, std::less<>>& p_seen)
{
    auto const event = std::ranges::find(p_story.events, p_path.back(), &StoryEvent::id);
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
/// A loop of @c after links through @p_event, that nothing can start
/// ("a -> b -> a"), or nothing. Such events wait for each other forever.
static std::optional<std::string> afterLoop(StorySpec const& p_story, StoryEvent const& p_event)
{
    std::set<std::string, std::less<>> const forced = forcedEvents(p_story);
    std::vector<std::string> path{ p_event.id };
    std::set<std::string, std::less<>> seen{ p_event.id };
    if (!loopsBack(p_story, forced, path, seen))
    {
        return std::nullopt;
    }
    std::string text;
    for (std::string const& id : path)
    {
        text += (text.empty() ? "" : " -> ") + id;
    }
    return text;
}

// -----------------------------------------------------------------------------
/// The story names events, actors and targets that exist.
static Result<void> validateStory(CellDesc const& p_cell, MissionSpec const& p_mission)
{
    StorySpec const& story = p_mission.story;
    CellDesc const& world = p_cell;
    for (auto const& [name, place] : story.places)
    {
        if (!place.of.empty() && findEntity(world, place.of) == nullptr)
        {
            return failure("story, place '" + name + "': 'of: " + place.of + "' is no entity of the world");
        }
    }
    std::map<std::string, int, std::less<>> ids;
    for (StoryEvent const& event : story.events)
    {
        if (event.id.empty() || ++ids[event.id] > 1)
        {
            return failure("story: every event needs an id, unique: '" + event.id + "'");
        }
    }
    auto known_event = [&](std::string const& p_id) { return ids.contains(p_id); };
    for (StoryEvent const& event : story.events)
    {
        std::string const where = "story, event '" + event.id + "'";
        if (!event.actor.empty())
        {
            EntityDesc const* actor = findEntity(world, event.actor);
            if (actor == nullptr || actor->type != EntityDesc::Type::Actor)
            {
                return fail(where, "actor '" + event.actor + "' is no entity of type actor");
            }
        }
        for (std::string const& id : event.after)
        {
            if (!known_event(id) || id == event.id)
            {
                return fail(where, "after '" + id + "': no other event of that id");
            }
        }
        if (std::optional<std::string> const loop = afterLoop(story, event))
        {
            return fail(where, "after: a loop that never starts (" + *loop + ")");
        }
        // Actions, and the actions of their branches.
        std::vector<StoryAction const*> actions;
        for (StoryAction const& action : event.actions)
        {
            actions.push_back(&action);
        }
        for (std::size_t i = 0; i < actions.size(); ++i)
        {
            StoryAction const& action = *actions[i];
            for (StoryBranch const& branch : action.branches)
            {
                for (StoryAction const& inner : branch.actions)
                {
                    actions.push_back(&inner);
                }
            }
            std::string const at = where + ", " + action.where;
            bool const body = action.type == StoryAction::Type::WalkTo ||
                              action.type == StoryAction::Type::FollowPath ||
                              action.type == StoryAction::Type::Follow ||
                              action.type == StoryAction::Type::TurnTo ||
                              action.type == StoryAction::Type::Say ||
                              action.type == StoryAction::Type::Play ||
                              action.type == StoryAction::Type::Expression ||
                              action.type == StoryAction::Type::Teleport ||
                              action.type == StoryAction::Type::Show;
            if (body && event.actor.empty())
            {
                return fail(at, "this action needs the 'actor:' of the event");
            }
            for (StoryTarget const& target : action.targets)
            {
                if (target.point)
                {
                    continue;
                }
                std::string const id = target.reference.substr(0, target.reference.find('.'));
                if (!story.places.contains(target.reference) && findEntity(world, id) == nullptr)
                {
                    return fail(at, "'" + target.reference + "' is no place nor entity");
                }
            }
            for (std::string const& id : action.events)
            {
                if (!known_event(id))
                {
                    return fail(at, "no event '" + id + "'");
                }
            }
            if ((action.type == StoryAction::Type::Set || action.type == StoryAction::Type::Add) &&
                !story.variables.contains(action.name))
            {
                return fail(at, "variable '" + action.name +
                                    "' is not declared in story.variables");
            }
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> validate(CellDesc const& p_cell, MissionSpec const& p_mission)
{
    ROBOTIK_TRY(validate(p_cell));
    ROBOTIK_TRY(validateStory(p_cell, p_mission));
    return success();
}

} // namespace robotik
