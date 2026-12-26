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
                                     std::vector<std::string> const& p_args)
{
    Args const args(p_args.begin() + 1, p_args.end());
    Truth value = Truth::Unknown;
    Knowledge const* const knowledge = p_mission.getKnowledge();
    if (knowledge != nullptr &&
        knowledge->getSchema().predicates.contains(p_args[0]))
    {
        Literal literal{ { p_args[0], { args.begin(), args.end() } } };
        std::ranges::transform(
            literal.atom.args, literal.atom.args.begin(), lowerCase);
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
    using Arguments = std::vector<std::string>;
    std::vector<ConditionQuery> queries;

    auto skill = [&p_mission](Arguments const& p_args,
                              int p_kind) -> std::optional<double>
    {
        SkillId const id = p_mission.skills().find(p_args[0]);
        if (id == NO_SKILL)
        {
            throw std::invalid_argument("unknown skill '" + p_args[0] + "'");
        }
        for (SkillRun const& run : p_mission.skills().trace())
        {
            if (run.skill != id)
            {
                continue;
            }
            bool const hit =
                p_kind == 0 ? run.state != SkillState::Waiting
                            : run.state == (p_kind == 1 ? SkillState::Succeeded
                                                        : SkillState::Failed);
            if (hit)
            {
                return 1.0;
            }
        }
        return 0.0;
    };
    queries.push_back({ "skill_started",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 0); } });
    queries.push_back({ "skill_succeeded",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 1); } });
    queries.push_back({ "skill_failed",
                        1U,
                        1U,
                        [skill](Arguments const& p_args)
                        { return skill(p_args, 2); } });

    // --- What the robot believes, to compare with the truth ---------------
    // (believed (in red_cube box)): what the planner and the role use; no
    // answer when the robot cannot tell.
    queries.push_back({ "believed",
                        1U,
                        std::numeric_limits<std::size_t>::max(),
                        [&p_mission](Arguments const& p_args)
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
