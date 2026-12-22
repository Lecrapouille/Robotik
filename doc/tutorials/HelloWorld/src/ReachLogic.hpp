// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <optional>
#include <vector>

// ****************************************************************************
//! Lesson 3: ask for a tool position, let inverse kinematics find the
//! joint angles.
//!
//! At reset, the target is the current tool pose moved three centimetres
//! along x. Inverse kinematics gives one angle per joint; each step commands
//! them and publishes the remaining distance as "reach.error".
// ****************************************************************************
class ReachLogic final: public robotik::ScenarioLogic
{
public:

    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override;

    [[nodiscard]] robotik::Length error() const
    {
        return m_error;
    }

private:

    robotik::LinkRef m_tool; //!< Tool frame, found once at reset.
    robotik::Pose m_target{};
    std::optional<std::vector<double>> m_solution;
    robotik::Length m_error{ 1.0 };
};
