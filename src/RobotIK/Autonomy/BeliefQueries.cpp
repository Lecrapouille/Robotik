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
    ConditionVocabulary vocabulary;
    vocabulary.metrics = { "time", "time_of_day" };
    auto add =
        [&vocabulary](char const* p_name, std::size_t p_count, auto p_answer)
    {
        vocabulary.queries.push_back(
            makeQuery(p_name, p_count, std::move(p_answer)));
    };
    using Answer = std::optional<double>;
    CellContext const* const context = &p_context;
    BeliefThresholds const limits = p_thresholds;

    // --- Persons: no answer about one not seen lately. ----------------------
    auto const person = [context, limits](QueryArgs const& p_args)
    { return fresh(*context, p_args[0], limits.max_age); };
    add("seen",
        1U,
        [person](QueryArgs const& p_args)
        { return person(p_args) != nullptr; });
    add("person_distance",
        1U,
        [context, person](QueryArgs const& p_args) -> Answer
        {
            WorldPerson const* who = person(p_args);
            return who != nullptr
                       ? Answer(
                             floorDistance(*who, robotPoint(*context)).value())
                       : std::nullopt;
        });
    add("approach_speed",
        1U,
        [context, person](QueryArgs const& p_args) -> Answer
        {
            WorldPerson const* who = person(p_args);
            return who != nullptr
                       ? Answer(
                             approachSpeed(*who, robotPoint(*context)).value())
                       : std::nullopt;
        });
    add("approaching",
        1U,
        [context, person, limits](QueryArgs const& p_args)
        {
            WorldPerson const* who = person(p_args);
            if (who == nullptr)
            {
                return false;
            }
            Vector3 const robot = robotPoint(*context);
            return approachSpeed(*who, robot) >= limits.approach_speed &&
                   floorDistance(*who, robot) <= limits.approach_range;
        });

    // --- Objects: no answer about one that the robot never saw. -------------
    add("confirmed",
        1U,
        [context](QueryArgs const& p_args) -> Answer
        {
            // No answer when objects are not tracked: no existence.
            WorldObject const* object = context->beliefs.find(p_args[0]);
            return object != nullptr && context->beliefs.getTracking()
                       ? Answer(object->existence.confirmed ? 1.0 : 0.0)
                       : std::nullopt;
        });
    auto const seenWithin =
        [context](WorldObject const& p_object, Seconds p_age)
    { return observed(p_object) && context->time - p_object.seen <= p_age; };
    add("visible",
        1U,
        [context, limits, seenWithin](QueryArgs const& p_args) -> Answer
        {
            WorldObject const* object = context->beliefs.find(p_args[0]);
            return object != nullptr
                       ? Answer(seenWithin(*object, limits.visible_age) ? 1.0
                                                                        : 0.0)
                       : std::nullopt;
        });
    add("located",
        1U,
        [context, limits, seenWithin](QueryArgs const& p_args) -> Answer
        {
            WorldObject const* object = context->beliefs.find(p_args[0]);
            if (object == nullptr)
            {
                return std::nullopt;
            }
            double const doubt = limits.located_doubt.value();
            bool const known =
                context->beliefs.getTracking()
                    ? object->existence.confirmed &&
                          object->position_variance <= doubt * doubt
                    : seenWithin(*object, limits.max_age);
            return known ? 1.0 : 0.0;
        });

    add("heard",
        2U,
        [context](QueryArgs const& p_args)
        {
            // Any microphone of the cell: a robot or the cell itself.
            auto const heard = [&p_args](Robot const* p_robot)
            {
                SensorSet const& sensors = p_robot->getSensors();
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
            return std::ranges::any_of(context->team, heard) ||
                   (context->devices != nullptr && heard(context->devices));
        });
    add("memory",
        1U,
        [context](QueryArgs const& p_args)
        { return context->beliefs.recall(p_args[0]).value_or(0.0); });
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
