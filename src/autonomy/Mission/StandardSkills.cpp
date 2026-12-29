// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StandardSkills.hpp"

#include "RobotIK/Autonomy/Skills/MotionSkills.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "RobotIK/Robot/RobotTeam.hpp"

#include <memory>
#include <string>
#include <utility>
#include <vector>

static constexpr int SKILL_PRIORITY = 100;
static constexpr int STOP_PRIORITY = 1000;
static constexpr int EMERGENCY_PRIORITY = 2000;

namespace robotik
{

// -----------------------------------------------------------------------------
void addStandardSkills(SkillScheduler& p_skills, RobotTeam& p_team)
{
    auto describe =
        [](std::string p_name, std::vector<ResourceRequirement> p_resources)
    {
        SkillSpec description;
        description.name = std::move(p_name);
        description.resources = std::move(p_resources);
        description.priority = SKILL_PRIORITY;
        return description;
    };

    // Home and Stop of each robot; "left.Home" when the team has several.
    auto const& robots = p_team.runtimes();
    for (std::unique_ptr<RobotRuntime> const& robot : robots)
    {
        ActuatorSet const& actuators = robot->robot().getActuators();
        std::string const scope =
            robots.size() > 1U ? robot->robot().getId() + "." : std::string();

        std::vector<ResourceRequirement> arm;
        if (auto const* group = actuators.findFirst<JointGroup>())
        {
            arm.push_back({ actuators.getResource(*group) });
        }
        std::vector<ResourceRequirement> everything;
        for (std::size_t i = 0; i < actuators.countDevices(); ++i)
        {
            everything.push_back(
                { actuators.getResource(i), Access::Exclusive });
        }
        if (!arm.empty())
        {
            SkillSpec home = describe(scope + "Home", arm);
            home.robot = robot->robot().getId();
            home.description = "Go back to the rest pose.";
            p_skills.add<HomeSkill>(std::move(home));
        }
        if (!everything.empty())
        {
            // TODO: go home after a stop. The rest state of a robot is its home
            // posture, but a robot that moves by itself just after "stop" is a
            // danger: today it freezes, and a person asks for Home. The GEMMA
            // (guide of the start and stop modes of a machine) names each
            // state: stop asked (A2) or emergency (D1), preparation (A5), back
            // to the initial state (A6), then rest at home (A1). Follow it
            // when the mission gets these modes.
            SkillSpec stop = describe(scope + "Stop", everything);
            stop.priority = STOP_PRIORITY;
            stop.urgent = true;
            stop.robot = robot->robot().getId();
            // A person who says "stop" never waits for the language model.
            stop.description = "Stop at once.";
            stop.keywords = { "stop", "halt", "arrête", "stoppe" };
            p_skills.add<StopSkill>(std::move(stop));

            // The button. It has no description: nobody asks for it in words,
            // because it also ends the balance of a walking robot.
            SkillSpec emergency =
                describe(scope + "EmergencyStop", std::move(everything));
            emergency.priority = EMERGENCY_PRIORITY;
            emergency.urgent = true;
            emergency.emergency = true;
            emergency.robot = robot->robot().getId();
            p_skills.add<StopSkill>(std::move(emergency));
        }
    }
}

} // namespace robotik
