// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Robot/Robot.hpp"
#include "RobotIK/Simulation/Assets/AssetResolver.hpp"
#include "RobotIK/Simulation/Package/StandaloneMission.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"

#include <utility>

namespace lesson
{

// ****************************************************************************
//! Swing the arm twice. One tick commands one target and never waits for it.
// ****************************************************************************
class Wave final: public robotik::Skill
{
public:

    explicit Wave(robotik::Revolute p_joint)
        : m_joint(p_joint)
    {
    }

    void reset() override
    {
        m_swings = 0;
    }

    robotik::Status tick(robotik::RobotContext& p_context, robotik::Seconds) override
    {
        auto& joints = p_context.robot.getJoints();
        robotik::Radians const target(m_swings % 2 == 0 ? 0.5 : -0.5);
        joints.moveTo(m_joint, target);

        // Only a measured arrival changes the direction of the next swing.
        if (joints.hasReached(m_joint, robotik::Radians(0.02)))
        {
            ++m_swings;
        }
        return m_swings >= 4 ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
    }

    void cancel(robotik::RobotContext& p_context) override
    {
        // Discard the outstanding target if another skill needs the arm.
        p_context.robot.getJoints().hold();
    }

private:

    robotik::Revolute m_joint;
    int m_swings = 0;
};

// -----------------------------------------------------------------------------
//! The world declares the arm resource that Wave reserves while it runs.
inline robotik::CellDesc loadArm()
{
    return robotik::require(robotik::loadWorld(
        "doc/tutorials/HelloWorld/worlds/arm.world.yaml",
        robotik::AssetResolver::standard()));
}

// -----------------------------------------------------------------------------
//! Resolve names once at setup. The scheduler calls tick with the typed handle.
inline robotik::SkillId addWave(robotik::SimulatedMission& p_mission)
{
    auto& arm = p_mission.cell().robot();
    robotik::SkillSpec spec;
    spec.name = "Wave";
    spec.resources = { arm.getResources().require("arm") };
    spec.priority = 100;
    return p_mission.skills().add<Wave>(
        std::move(spec), arm.getJoints().requireRevolute("joint1"));
}

} // namespace lesson
