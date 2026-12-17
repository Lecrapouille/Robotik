// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "WaveSkill.hpp"

#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Robot/Robot.hpp"

// -----------------------------------------------------------------------------
void WaveSkill::reset()
{
    m_waves = 0;
}

// -----------------------------------------------------------------------------
robotik::Status WaveSkill::tick(robotik::RobotContext& p_context,
                                robotik::Seconds /*p_dt*/)
{
    robotik::JointSet& joints = p_context.robot.getJoints();
    robotik::Radians const target((m_waves % 2 == 0) ? 0.5 : -0.5);
    joints.moveTo(m_base, target);
    if (joints.hasReached(m_base, robotik::Radians(0.02)))
    {
        ++m_waves;
    }
    return m_waves >= 4 ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
}

// -----------------------------------------------------------------------------
void WaveSkill::cancel(robotik::RobotContext& p_context)
{
    // Cancelled or preempted: stop where we are.
    p_context.robot.getJoints().hold();
}

// -----------------------------------------------------------------------------
void SkillsLogic::setup(robotik::SimulatedMission& p_mission,
                        robotik::SceneView* /*p_view*/)
{
    // The skill reserves the actuator "arm" while it runs: no other skill
    // can move the arm at the same time.
    robotik::SkillSpec wave;
    wave.name = "Wave";
    wave.resources = { p_mission.cell().robot().getResources().require("arm") };
    wave.priority = 100;
    p_mission.skills().add<WaveSkill>(
        std::move(wave), p_mission.cell().robot().getJoints().requireRevolute("joint1"));
}
