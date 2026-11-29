// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Mission/MissionSpec.hpp"

#include <algorithm>
#include <map>
#include <stdexcept>

namespace robotik
{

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
/// The story names events, actors and targets that exist.
static Result<void> validateStory(CellDesc const& p_cell, MissionSpec const& p_mission)
{
    StorySpec const& story = p_mission.story;
    CellDesc const& world = p_cell;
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

Result<void> validate(CellDesc const& p_cell, MissionSpec const& p_mission)
{
    ROBOTIK_TRY(validate(p_cell));
    ROBOTIK_TRY(validateStory(p_cell, p_mission));
    return success();
}

} // namespace robotik
