// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include "UI/Colors.hpp"

#include <imgui.h>

#include <algorithm>
#include <string>
#include <vector>

inline ImVec4 colorOf(robotik::SkillState p_state)
{
    switch (p_state)
    {
        case robotik::SkillState::Idle:
            return GREY;
        case robotik::SkillState::Waiting:
            return BLUE;
        case robotik::SkillState::Running:
        case robotik::SkillState::Stopping:
            return ORANGE;
        case robotik::SkillState::Succeeded:
            return GREEN;
        case robotik::SkillState::Failed:
            return RED;
        case robotik::SkillState::Cancelled:
            return GREY;
    }
    return GREY;
}

inline std::string skillOwnerName(robotik::SkillScheduler const& p_skills,
                                  robotik::ResourceId p_resource)
{
    if (p_skills.resources().owner(p_resource) == robotik::NO_OWNER)
    {
        return "-";
    }
    robotik::SkillId const holder = p_skills.holder(p_resource);
    return holder == robotik::NO_SKILL ? "(external)" : p_skills.name(holder);
}

namespace skill_detail
{

struct HeldResource
{
    std::string name;
    std::string holder;
    bool unavailable = false;
};

inline std::vector<HeldResource>
blockingResources(robotik::SkillScheduler const& p_skills,
                  robotik::ResourceManager const& p_resources,
                  robotik::SkillId p_id)
{
    std::vector<HeldResource> found;
    for (robotik::ResourceRequirement const& need :
         p_skills.description(p_id).resources)
    {
        if (!p_resources.isAvailable(need.id))
        {
            found.push_back({ p_resources.name(need.id), {}, true });
            continue;
        }
        bool const taken = p_resources.owner(need.id) != robotik::NO_OWNER &&
                           p_skills.holder(need.id) != p_id;
        bool const shared = need.access == robotik::Access::Exclusive &&
                            p_resources.countUsers(need.id) > 0U;
        if (!taken && !shared)
        {
            continue;
        }
        found.push_back(
            { p_resources.name(need.id),
              taken ? skillOwnerName(p_skills, need.id) : std::string(),
              false });
    }
    return found;
}

inline std::string formatHeld(std::vector<HeldResource> const& p_held)
{
    if (p_held.empty())
    {
        return {};
    }
    std::string const& holder = p_held.front().holder;
    bool const same = std::ranges::all_of(
        p_held,
        [&](HeldResource const& p_item) noexcept
        { return !p_item.unavailable && p_item.holder == holder; });
    std::string text;
    if (same)
    {
        for (HeldResource const& item : p_held)
        {
            if (!text.empty())
            {
                text += ", ";
            }
            text += item.name;
        }
        if (!holder.empty())
        {
            text += " (";
            text += holder;
            text += ")";
        }
        return text;
    }
    for (HeldResource const& item : p_held)
    {
        if (!text.empty())
        {
            text += ", ";
        }
        text += item.name;
        if (item.unavailable)
        {
            text += " (unavailable)";
        }
        else if (!item.holder.empty())
        {
            text += " (";
            text += item.holder;
            text += ")";
        }
    }
    return text;
}

} // namespace skill_detail

inline std::string skillWhy(robotik::SkillScheduler const& p_skills,
                            robotik::ResourceManager const& p_resources,
                            robotik::SkillId p_id)
{
    robotik::SkillReason const reason = p_skills.reason(p_id);
    if (reason == robotik::SkillReason::None)
    {
        return {};
    }
    if (reason == robotik::SkillReason::Failed)
    {
        std::string const& why = p_skills.skill(p_id).failure().why;
        return why.empty() ? std::string("failed (the skill gave no reason)")
                           : "failed: " + why;
    }
    if (reason == robotik::SkillReason::Precondition)
    {
        std::string text = robotik::toString(reason);
        if (robotik::Precondition const* failed = p_skills.precondition(p_id))
        {
            text += ": ";
            text += failed->text;
        }
        return text;
    }
    std::vector<skill_detail::HeldResource> held =
        skill_detail::blockingResources(p_skills, p_resources, p_id);
    if (held.empty())
    {
        robotik::ResourceId const blocker = p_skills.blocker(p_id);
        if (blocker == robotik::NO_RESOURCE)
        {
            return robotik::toString(reason);
        }
        bool const unavailable = reason == robotik::SkillReason::Unavailable ||
                                 reason == robotik::SkillReason::ResourceLost;
        bool const named =
            !unavailable && p_resources.owner(blocker) != robotik::NO_OWNER;
        held.push_back(
            { p_resources.name(blocker),
              named ? skillOwnerName(p_skills, blocker) : std::string(),
              unavailable });
    }
    std::string text = robotik::toString(reason);
    text += ": ";
    text += skill_detail::formatHeld(held);
    return text;
}
