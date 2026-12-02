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

namespace robotik
{

// -----------------------------------------------------------------------------
/// Where the robot is in the frame of the beliefs.
static Vector3 robotPoint(RobotContext const& p_context)
{
    return p_context.team.empty() ? Vector3::ZERO
                                  : p_context.robot.getBase().pose.position;
}

// -----------------------------------------------------------------------------
/// The person @p p_name if the robot saw it less than @p p_max_age ago.
static WorldPerson const* fresh(RobotContext const& p_context,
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
ConditionVocabulary beliefVocabulary(RobotContext const& p_context,
                                     BeliefThresholds const& p_thresholds)
{
    using Arguments = std::vector<std::string>;
    RobotContext const* const context = &p_context;
    ConditionVocabulary vocabulary;
    vocabulary.metrics.emplace_back("time");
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
              SensorSet const& sensors = context->robot.getSensors();
              for (std::size_t i = 0; i < sensors.countDevices(); ++i)
              {
                  auto const* ear =
                      dynamic_cast<Microphone const*>(&sensors[i]);
                  if (ear != nullptr && ear->hasHeard(p_args[0], p_args[1]))
                  {
                      return 1.0;
                  }
              }
              return 0.0;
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
Metrics beliefMetrics(RobotContext const& p_context)
{
    Metrics metrics;
    metrics.set("time", p_context.time.value());
    return metrics;
}

} // namespace robotik
