// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Robot/Joints.hpp"

// ****************************************************************************
//! Lesson 2: command a joint, read the tool pose.
//!
//! The base joint follows a sine around its home angle. Each step reads the
//! pose of the tool frame (forward kinematics) and publishes how far the
//! joint swung. The scenario logic succeeds after six seconds.
// ****************************************************************************
class WaveLogic final: public robotik::ScenarioLogic
{
public:

    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override;

private:

    robotik::Revolute m_base;
    double m_swing = 0.0;
    double m_tool_y = 0.0;
};
