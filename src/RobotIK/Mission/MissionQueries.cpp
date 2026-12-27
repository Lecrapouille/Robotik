// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "MissionQueries.hpp"

#include "RobotIK/Autonomy/BeliefQueries.hpp"
#include "RobotIK/Mission/Mission.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Answers (believed predicate arg ...): what the planner and the role use.
static std::optional<double> believe(Mission const& p_mission,
                                     QueryArgs const& p_args)
{
    Args const args(p_args.begin() + 1, p_args.end());
    Truth value = Truth::Unknown;
    Knowledge const* const knowledge = p_mission.getKnowledge();
    if (knowledge != nullptr &&
        knowledge->getSchema().predicates.contains(p_args[0]))
    {
        Literal const literal{ { p_args[0], { args.begin(), args.end() } } };
        if (Result<void> const fits = knowledge->check(literal); !fits)
        {
            throw std::invalid_argument("(believed " + toString(literal) +
                                        "): " + fits.error());
        }
        value = knowledge->evaluate(literal, p_mission.getCellContext());
    }
    else if (Observer const* const observer =
                 p_mission.planning().observer(p_args[0]))
    {
        value =
            (*observer)(p_mission.getCellContext(), args); // Without a planner.
    }
    else
    {
        throw std::invalid_argument(
            "'" + p_args[0] +
            "' is neither a predicate of the PDDL domain nor an observer of "
            "the scenario logic");
    }
    return value == Truth::Unknown
               ? std::nullopt
               : std::optional(value == Truth::True ? 1.0 : 0.0);
}

// -----------------------------------------------------------------------------
std::vector<ConditionQuery> missionQueries(Mission const& p_mission)
{
    std::vector<ConditionQuery> queries;
    auto const skill = [&](char const* p_name, auto p_hit)
    {
        queries.push_back(makeQuery(
            p_name,
            1U,
            [&p_mission, p_hit](QueryArgs const& p_args)
            {
                SkillScheduler const& skills = p_mission.skills();
                SkillId const id = skills.find(p_args[0]);
                if (id == NO_SKILL && !skills.serves(p_args[0]))
                {
                    throw std::invalid_argument("unknown skill '" + p_args[0] +
                                                "'");
                }
                return std::ranges::any_of(
                    skills.trace(),
                    [&](SkillRun const& p_run)
                    { return p_run.skill == id && p_hit(p_run.state); });
            }));
    };
    skill("skill_started",
          [](SkillState p_state) { return p_state != SkillState::Waiting; });
    skill("skill_succeeded",
          [](SkillState p_state) { return p_state == SkillState::Succeeded; });
    skill("skill_failed",
          [](SkillState p_state) { return p_state == SkillState::Failed; });

    // --- What the robot believes, to compare with the truth ---------------
    // (believed (in red_cube box)): what the planner and the role use; no
    // answer when the robot cannot tell.
    queries.push_back({ "believed",
                        1U,
                        std::numeric_limits<std::size_t>::max(),
                        [&p_mission](QueryArgs const& p_args)
                        { return believe(p_mission, p_args); },
                        true });
    queries.push_back(inputQuery(p_mission.getSpec().inputs));
    // What the robot knows of the objects: an assertion may ask it as a
    // tree does.
    BeliefThresholds thresholds;
    thresholds.max_age = p_mission.getSpec().perception.max_age;
    for (ConditionQuery& query :
         beliefVocabulary(p_mission.getCellContext(), thresholds).queries)
    {
        if (query.name == "confirmed" || query.name == "visible" ||
            query.name == "located" || query.name == "memory")
        {
            queries.push_back(std::move(query));
        }
    }
    return queries;
}

} // namespace robotik
