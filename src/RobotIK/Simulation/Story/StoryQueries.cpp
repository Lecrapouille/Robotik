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
    using Arguments = std::vector<std::string>;
    auto boolean = [](bool p_value) { return p_value ? 1.0 : 0.0; };
    StorySpec const* story = &p_spec;
    CellDesc const* desc = &p_desc;
    // The arguments are checked on the description: the conditions of the
    // story itself are compiled before the story exists, and read 0 then.
    auto event = [story](std::string const& p_id)
    {
        if (std::ranges::none_of(story->events,
                                 [&](StoryEvent const& p_event) noexcept
                                 { return p_event.id == p_id; }))
        {
            throw std::invalid_argument("the story has no event '" + p_id +
                                        "'");
        }
    };
    auto actor = [desc](std::string const& p_id)
    {
        EntityDesc const* spec = findEntity(*desc, p_id);
        if (spec == nullptr || spec->type != EntityDesc::Type::Actor)
        {
            throw std::invalid_argument("'" + p_id +
                                        "' is no actor of the world");
        }
    };
    auto eventQuery = [p_story, event](char const* p_name, auto p_answer)
    {
        return ConditionQuery{
            p_name,
            1U,
            1U,
            [p_story, event, p_answer](
                Arguments const& p_args) -> std::optional<double>
            {
                event(p_args[0]);
                Story const* const played = p_story();
                return played != nullptr ? p_answer(*played, p_args[0]) : 0.0;
            }
        };
    };
    queries.push_back(
        eventQuery("event_started",
                   [boolean](Story const& p_played, std::string const& p_id)
                   { return boolean(p_played.requireStarts(p_id) > 0U); }));
    queries.push_back(
        eventQuery("event_running",
                   [boolean](Story const& p_played, std::string const& p_id)
                   {
                       EventPhase const phase = p_played.requirePhase(p_id);
                       return boolean(phase == EventPhase::Running ||
                                      phase == EventPhase::Delaying);
                   }));
    queries.push_back(eventQuery(
        "event_done",
        [boolean](Story const& p_played, std::string const& p_id)
        { return boolean(p_played.requireCompletions(p_id) > 0U); }));
    queries.push_back(
        eventQuery("event_failed",
                   [boolean](Story const& p_played, std::string const& p_id)
                   { return boolean(p_played.requireFailures(p_id) > 0U); }));
    queries.push_back(eventQuery(
        "event_cancelled",
        [boolean](Story const& p_played, std::string const& p_id)
        { return boolean(p_played.requireCancellations(p_id) > 0U); }));
    queries.push_back(eventQuery(
        "event_count",
        [](Story const& p_played, std::string const& p_id)
        { return static_cast<double>(p_played.requireCompletions(p_id)); }));
    queries.push_back(
        { "story_var",
          1U,
          1U,
          [p_story, story](Arguments const& p_args) -> std::optional<double>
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
          } });
    queries.push_back({ "said",
                        2U,
                        2U,
                        [p_story, p_pose, boolean](
                            Arguments const& p_args) -> std::optional<double>
                        {
                            // The person of dialog.user has no body.
                            if (p_args[0] != USER_SPEAKER)
                            {
                                static_cast<void>(p_pose(p_args[0]));
                            }
                            Story const* const played = p_story();
                            return boolean(played != nullptr &&
                                           played->said(p_args[0], p_args[1]));
                        } });
    // What a sentence tells or asks: (told woman name), (asked robot host).
    auto slotQuery =
        [p_story, p_pose, boolean](char const* p_name, auto p_answer)
    {
        return ConditionQuery{
            p_name,
            2U,
            2U,
            [p_story, p_pose, boolean, p_answer](
                Arguments const& p_args) -> std::optional<double>
            {
                static_cast<void>(p_pose(p_args[0]));
                Story const* const played = p_story();
                return boolean(played != nullptr &&
                               p_answer(*played, p_args[0], p_args[1]));
            }
        };
    };
    queries.push_back(slotQuery("told",
                                [](Story const& p_played,
                                   std::string const& p_who,
                                   std::string const& p_slot)
                                { return p_played.told(p_who, p_slot); }));
    queries.push_back(slotQuery("asked",
                                [](Story const& p_played,
                                   std::string const& p_who,
                                   std::string const& p_slot)
                                { return p_played.asked(p_who, p_slot); }));
    auto actorQuery = [p_story, actor](char const* p_name, auto p_answer)
    {
        return ConditionQuery{
            p_name,
            1U,
            1U,
            [p_story, actor, p_answer](
                Arguments const& p_args) -> std::optional<double>
            {
                actor(p_args[0]);
                Story const* const played = p_story();
                return played != nullptr ? p_answer(*played, p_args[0]) : 0.0;
            }
        };
    };
    queries.push_back(
        actorQuery("speaking",
                   [boolean](Story const& p_played, std::string const& p_id)
                   { return boolean(p_played.requireSpeaking(p_id)); }));
    queries.push_back(
        actorQuery("shown",
                   [boolean](Story const& p_played, std::string const& p_id)
                   { return boolean(p_played.requireShown(p_id)); }));
    queries.push_back(
        actorQuery("actor_speed",
                   [](Story const& p_played, std::string const& p_id)
                   { return p_played.requireSpeed(p_id).value(); }));
    queries.push_back(
        { "expression",
          2U,
          2U,
          [p_story, actor](Arguments const& p_args) -> std::optional<double>
          {
              actor(p_args[0]);
              Story const* const played = p_story();
              return played != nullptr
                         ? played->expression(p_args[0], p_args[1])
                         : 0.0;
          } });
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
    queries.push_back(
        { "at",
          2U,
          3U,
          [p_pose, point, boolean](
              Arguments const& p_args) -> std::optional<double>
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
                      throw std::invalid_argument("(at a b tolerance): '" +
                                                  word + "' is no number");
                  }
              }
              return boolean(std::hypot(b.x - a.x, b.y - a.y) <= tolerance);
          } });
    queries.push_back(
        { "heading_error",
          2U,
          2U,
          [p_pose, point](Arguments const& p_args) -> std::optional<double>
          {
              Pose const a = p_pose(p_args[0]);
              Vector3 const b = point(p_args[1]);
              double const toward =
                  std::atan2(b.y - a.position.y, b.x - a.position.x);
              return std::abs(std::remainder(toward - yaw(a.rotation).value(),
                                             2.0 * 3.14159265358979323846));
          } });
    return queries;
}

} // namespace robotik
