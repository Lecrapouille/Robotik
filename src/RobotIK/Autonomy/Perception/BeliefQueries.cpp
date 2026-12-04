// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Perception/BeliefQueries.hpp"

#include "RobotIK/Autonomy/Perception/WorldModel.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Robot/Sensors/Microphone.hpp"

#include <algorithm>

namespace robotik
{

// -----------------------------------------------------------------------------
/// Where the robot of the cell is in the frame of the beliefs: a robot
/// alone keeps them in its base frame, so it is at their origin.
/// @throws std::logic_error when the cell has several robots: a distance
///   "to the robot" would not say which one.
static Vector3 robotPoint(CellContext const& p_context)
{
    if (p_context.team.size() > 1U)
    {
        (void)onlyRobot(p_context); // Throws: names the robots to choose.
    }
    return Vector3::ZERO;
}

// -----------------------------------------------------------------------------
/// The person @p p_name if the robot saw it less than @p p_max_age ago.
static WorldPerson const* fresh(CellContext const& p_context,
                                std::string const& p_name,
                                Seconds p_max_age)
{
    WorldPerson const* person = p_context.world_model.findPerson(p_name);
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
                      if (ear != nullptr &&
                          ear->hasHeard(p_args[0], p_args[1]))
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
          { return context->world_model.recall(p_args[0]).value_or(0.0); } });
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
