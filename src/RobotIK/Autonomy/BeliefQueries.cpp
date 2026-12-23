// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/BeliefQueries.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Where the robot of the cell is in the frame of the beliefs: at their
//! origin when they are in its base frame, at its estimated base when they
//! are in the world frame.
//! @throws std::logic_error when the cell has several robots: a distance
//!   "to the robot" would not say which one.
static Vector3 robotPoint(CellContext const& p_context)
{
    if (isInBaseFrame(p_context))
    {
        return Vector3::ZERO;
    }
    return onlyRobot(p_context).getBase().pose.position; // Throws: several.
}

// -----------------------------------------------------------------------------
//! The person @p p_name if the robot saw it less than @p p_max_age ago.
static WorldPerson const* fresh(CellContext const& p_context,
                                std::string const& p_name,
                                Seconds p_max_age)
{
    WorldPerson const* person = p_context.beliefs.findPerson(p_name);
    if (person == nullptr || p_context.time - person->seen > p_max_age)
    {
        return nullptr;
    }
    return person;
}

// -----------------------------------------------------------------------------
ConditionVocabulary beliefVocabulary(CellContext const& p_context,
                                     BeliefThresholds const& p_thresholds)
{
    using Arguments = std::vector<std::string>;
    CellContext const* const context = &p_context;
    ConditionVocabulary vocabulary;
    vocabulary.metrics.emplace_back("time");
    vocabulary.metrics.emplace_back("time_of_day");
    vocabulary.queries.push_back(
        { "seen",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              return fresh(*context, p_args[0], p_thresholds.max_age) != nullptr
                         ? 1.0
                         : 0.0;
          } });
    vocabulary.queries.push_back(
        { "confirmed",
          1U,
          1U,
          [context](Arguments const& p_args) -> std::optional<double>
          {
              // No answer when objects are not tracked: no existence.
              WorldObject const* object = context->beliefs.find(p_args[0]);
              if (object == nullptr || !context->beliefs.getTracking())
              {
                  return std::nullopt;
              }
              return object->existence.confirmed ? 1.0 : 0.0;
          } });
    vocabulary.queries.push_back(
        { "visible",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              WorldObject const* object = context->beliefs.find(p_args[0]);
              if (object == nullptr)
              {
                  return std::nullopt;
              }
              return observed(*object) && context->time - object->seen <=
                                              p_thresholds.visible_age
                         ? 1.0
                         : 0.0;
          } });
    vocabulary.queries.push_back(
        { "located",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              WorldObject const* object = context->beliefs.find(p_args[0]);
              if (object == nullptr)
              {
                  return std::nullopt;
              }
              if (context->beliefs.getTracking())
              {
                  double const doubt = p_thresholds.located_doubt.value();
                  return object->existence.confirmed &&
                                 object->position_variance <= doubt * doubt
                             ? 1.0
                             : 0.0;
              }
              return observed(*object) && context->time - object->seen <=
                                              p_thresholds.max_age
                         ? 1.0
                         : 0.0;
          } });
    vocabulary.queries.push_back(
        { "person_distance",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              WorldPerson const* person =
                  fresh(*context, p_args[0], p_thresholds.max_age);
              if (person == nullptr)
              {
                  return std::nullopt;
              }
              return floorDistance(*person, robotPoint(*context)).value();
          } });
    vocabulary.queries.push_back(
        { "approach_speed",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              WorldPerson const* person =
                  fresh(*context, p_args[0], p_thresholds.max_age);
              if (person == nullptr)
              {
                  return std::nullopt;
              }
              return approachSpeed(*person, robotPoint(*context)).value();
          } });
    vocabulary.queries.push_back(
        { "approaching",
          1U,
          1U,
          [context,
           p_thresholds](Arguments const& p_args) -> std::optional<double>
          {
              WorldPerson const* person =
                  fresh(*context, p_args[0], p_thresholds.max_age);
              if (person == nullptr)
              {
                  return 0.0;
              }
              Vector3 const robot = robotPoint(*context);
              bool const comes =
                  approachSpeed(*person, robot) >=
                      p_thresholds.approach_speed &&
                  floorDistance(*person, robot) <= p_thresholds.approach_range;
              return comes ? 1.0 : 0.0;
          } });
    vocabulary.queries.push_back(
        { "heard",
          2U,
          2U,
          [context](Arguments const& p_args) -> std::optional<double>
          {
              // Any microphone of the cell: a robot or the cell itself.
              auto heard = [&p_args](Robot const& p_robot)
              {
                  SensorSet const& sensors = p_robot.getSensors();
                  for (std::size_t i = 0; i < sensors.countDevices(); ++i)
                  {
                      auto const* ear =
                          dynamic_cast<Microphone const*>(&sensors[i]);
                      if (ear != nullptr && ear->hasHeard(p_args[0], p_args[1]))
                      {
                          return true;
                      }
                  }
                  return false;
              };
              bool const any =
                  std::ranges::any_of(context->team,
                                      [&heard](Robot const* p_robot)
                                      { return heard(*p_robot); }) ||
                  (context->devices != nullptr && heard(*context->devices));
              return any ? 1.0 : 0.0;
          } });
    vocabulary.queries.push_back(
        { "memory",
          1U,
          1U,
          [context](Arguments const& p_args) -> std::optional<double>
          { return context->beliefs.recall(p_args[0]).value_or(0.0); } });
    return vocabulary;
}

// -----------------------------------------------------------------------------
Metrics beliefMetrics(CellContext const& p_context)
{
    Metrics metrics;
    metrics.set("time", p_context.time.value());
    metrics.set("time_of_day", p_context.time_of_day.value());
    return metrics;
}

} // namespace robotik
