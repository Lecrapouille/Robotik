// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Robot/Joints.hpp"

// ****************************************************************************
//! Lesson 4: a skill. It swings the base joint left, right, left,
//! right, then succeeds.
//!
//! A skill only sees the @ref robotik::RobotContext: the robot API and its
//! beliefs. It cannot tell a simulation from a real robot.
// ****************************************************************************
class WaveSkill final: public robotik::Skill
{
public:

    //! @param p_base The joint to swing, found once when the skill is added.
    explicit WaveSkill(robotik::Revolute p_base)
        : m_base(p_base)
    {
    }

    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;

private:

    robotik::Revolute m_base;
    int m_waves = 0;
};

// ****************************************************************************
//! Lesson 4: registers the skill "Wave". The behavior tree of the
//! scenario calls it by that name.
// ****************************************************************************
class SkillsLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* p_view) override;
};
