// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Story/StoryQueries.hpp"

#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Simulation/Story/Story.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>

namespace robotik
{

// ----------------------------------------------------------------------------
std::vector<ConditionQuery>
storyQueries(StorySpec const& p_spec,
             CellDesc const& p_desc,
             std::function<Story const*()> p_story,
             std::function<Pose(std::string_view)> p_pose)
{
    std::vector<ConditionQuery> queries;
    StorySpec const* story = &p_spec;
    CellDesc const* desc = &p_desc;
    // The arguments are checked on the description: the conditions of the
    // story itself are compiled before the story exists, and read 0 then.
    auto const add = [&queries, p_story](char const* p_name,
                                         std::size_t p_count,
                                         auto p_check,
                                         auto p_answer)
    {
        queries.push_back(makeQuery(
            p_name,
            p_count,
            [p_story, p_check, p_answer](QueryArgs const& p_args)
            {
                p_check(p_args[0]);
                Story const* const played = p_story();
                return played != nullptr
                           ? static_cast<double>(p_answer(*played, p_args))
                           : 0.0;
            }));
    };

    // --- Events -------------------------------------------------------------
    auto const event = [&add, story](char const* p_name, auto p_answer)
    {
        add(
            p_name,
            1U,
            [story](std::string const& p_id)
            {
                if (std::ranges::find(story->events, p_id, &StoryEvent::id) ==
                    story->events.end())
                {
                    throw std::invalid_argument("the story has no event '" +
                                                p_id + "'");
                }
            },
            [p_answer](Story const& p_played, QueryArgs const& p_args)
            { return p_answer(p_played.requireEvent(p_args[0])); });
    };
    using Event = Story::EventView;
    event("event_started", [](Event const& e) { return e.starts > 0U; });
    event("event_running",
          [](Event const& e)
          {
              return e.phase == EventPhase::Running ||
                     e.phase == EventPhase::Delaying;
          });
    event("event_done", [](Event const& e) { return e.completions > 0U; });
    event("event_failed", [](Event const& e) { return e.failures > 0U; });
    event("event_cancelled",
          [](Event const& e) { return e.cancellations > 0U; });
    event("event_count", [](Event const& e) { return e.completions; });

    // --- Variables and sentences --------------------------------------------
    queries.push_back(makeQuery(
        "story_var",
        1U,
        [p_story, story](QueryArgs const& p_args)
        {
            auto const found = story->variables.find(p_args[0]);
            if (found == story->variables.end())
            {
                throw std::invalid_argument("the story has no variable '" +
                                            p_args[0] + "'");
            }
            Story const* const played = p_story();
            return played != nullptr ? played->requireVariable(p_args[0])
                                     : found->second;
        }));
    auto const body = [p_pose](std::string const& p_id)
    { static_cast<void>(p_pose(p_id)); };
    add(
        "said",
        2U,
        [body](std::string const& p_id)
        {
            // The person of dialog.user has no body.
            if (p_id != USER_SPEAKER)
            {
                body(p_id);
            }
        },
        [](Story const& p_played, QueryArgs const& p_args)
        { return p_played.said(p_args[0], p_args[1]); });
    // What a sentence tells or asks: (told woman name), (asked robot host).
    add("told",
        2U,
        body,
        [](Story const& p_played, QueryArgs const& p_args)
        { return p_played.told(p_args[0], p_args[1]); });
    add("asked",
        2U,
        body,
        [](Story const& p_played, QueryArgs const& p_args)
        { return p_played.asked(p_args[0], p_args[1]); });

    // --- Actors -------------------------------------------------------------
    auto const actor =
        [&add, desc](char const* p_name, std::size_t p_count, auto p_answer)
    {
        add(
            p_name,
            p_count,
            [desc](std::string const& p_id)
            {
                EntityDesc const* spec = findEntity(*desc, p_id);
                if (spec == nullptr || spec->type != EntityDesc::Type::Actor)
                {
                    throw std::invalid_argument("'" + p_id +
                                                "' is no actor of the world");
                }
            },
            [p_answer](Story const& p_played, QueryArgs const& p_args)
            { return p_answer(p_played.requireActor(p_args[0]), p_args); });
    };
    using Actor = Story::ActorView;
    actor("speaking",
          1U,
          [](Actor const& a, QueryArgs const&) { return a.speaking; });
    actor(
        "shown", 1U, [](Actor const& a, QueryArgs const&) { return a.shown; });
    actor("actor_speed",
          1U,
          [](Actor const& a, QueryArgs const&) { return a.speed.value(); });
    actor("expression",
          2U,
          [](Actor const& a, QueryArgs const& p_args)
          { return a.expression == p_args[1] ? a.expression_weight : 0.0; });

    // --- Places -------------------------------------------------------------
    // Where a target of the story is: a place, an entity, entity.frame.
    auto point = [p_pose, story](std::string const& p_target)
    {
        if (auto const place = story->places.find(p_target);
            place != story->places.end())
        {
            return placePoint(
                place->second,
                place->second.of.empty() ? Pose{} : p_pose(place->second.of));
        }
        return p_pose(p_target).position;
    };
    queries.push_back(makeQuery(
        "at",
        2U,
        [p_pose, point](QueryArgs const& p_args)
        {
            Vector3 const a = p_pose(p_args[0]).position;
            Vector3 const b = point(p_args[1]);
            double tolerance = 0.5;
            if (p_args.size() == 3U)
            {
                // The whole word must be a number: "0.5m" is refused.
                std::string const& word = p_args[2];
                char const* const end = word.data() + word.size();
                auto const [last, error] =
                    std::from_chars(word.data(), end, tolerance);
                if (error != std::errc{} || last != end)
                {
                    throw std::invalid_argument("(at a b tolerance): '" + word +
                                                "' is no number");
                }
            }
            return std::hypot(b.x - a.x, b.y - a.y) <= tolerance;
        }));
    queries.back().max_args = 3U;
    queries.push_back(makeQuery(
        "heading_error",
        2U,
        [p_pose, point](QueryArgs const& p_args)
        {
            Pose const a = p_pose(p_args[0]);
            Vector3 const b = point(p_args[1]);
            double const toward =
                std::atan2(b.y - a.position.y, b.x - a.position.x);
            return std::abs(std::remainder(toward - yaw(a.rotation).value(),
                                           2.0 * std::numbers::pi));
        }));
    return queries;
}

} // namespace robotik
