// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "StationScenario.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Simulation/Package/Factory.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"

#include <algorithm>

// -----------------------------------------------------------------------------
void StationScenario::reset(robotik::SimulatedMission& p_mission,
                         robotik::Seed /*p_seed*/)
{
    // The same plugin loads both stations. Only their timing and arc differ.
    robotik::ConfigNode const& parameters = p_mission.getParameters();
    m_work = robotik::require(parameters.quantity("work", m_work));
    m_swing = robotik::require(parameters.quantity("swing", m_swing));

    // Resolve the joint once per run and restart the part counters.
    m_base = p_mission.cell().robot().getJoints().requireRevolute("joint1");
    m_phase = Phase::Idle;
    m_since = robotik::Seconds{};
    m_parts_in = 0.0;
    m_parts_out = 0.0;
}

// -----------------------------------------------------------------------------
//! Sweep from input to output and hold the final target under back pressure.
void StationScenario::advancePart(robotik::RobotContext& p_context)
{
    auto& joints = p_context.robot.getJoints();
    auto const home = joints.getHome(m_base);
    // Progress from 0 to 1 maps to an offset from +swing to -swing.
    double const done = std::clamp(
        (p_context.time - m_since).value() / m_work.value(), 0.0, 1.0);
    joints.moveTo(m_base, home + m_swing * (1.0 - 2.0 * done));
    if (done >= 1.0)
    {
        m_phase = Phase::Blocked;
    }
}

// -----------------------------------------------------------------------------
void StationScenario::act(robotik::RobotContext& p_context, robotik::Seconds /*p_dt*/)
{
    robotik::Beliefs const& beliefs = p_context.beliefs;
    switch (m_phase)
    {
        // Consume a part exactly once, when the upstream station has one.
        case Phase::Idle:
        {
            auto& joints = p_context.robot.getJoints();
            joints.moveTo(m_base, joints.getHome(m_base) + m_swing);
            if (robotik::Factory::hasPart(beliefs))
            {
                m_phase = Phase::Working;
                m_since = p_context.time;
                m_parts_in += 1.0;
            }
            break;
        }
        case Phase::Working:
            advancePart(p_context);
            break;
        // Keep the finished part until the downstream buffer has room.
        case Phase::Blocked:
            if (robotik::Factory::hasRoom(beliefs))
            {
                m_phase = Phase::Idle;
                m_parts_out += 1.0;
            }
            break;
    }
}

// -----------------------------------------------------------------------------
void StationScenario::measure(robotik::SimulatedMission const& /*p_mission*/,
                           robotik::Metrics& p_metrics) const
{
    // The factory transfers only the increments since the previous tick.
    p_metrics.set(robotik::Factory::PARTS_IN, m_parts_in);
    p_metrics.set(robotik::Factory::PARTS_OUT, m_parts_out);
}
