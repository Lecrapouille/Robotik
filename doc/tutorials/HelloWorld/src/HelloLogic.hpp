// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

// ****************************************************************************
//! Lesson 1: the smallest scenario logic.
//!
//! It counts the simulation steps, publishes the count as the metric
//! "hello.ticks", and succeeds after two seconds. The scenario file asserts
//! on that metric.
// ****************************************************************************
class HelloLogic final: public robotik::ScenarioLogic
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

    double m_ticks = 0.0;
};
