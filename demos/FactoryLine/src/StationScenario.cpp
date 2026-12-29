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
    robotik::ConfigNode const& parameters = p_mission.getParameters();
    m_work = robotik::require(parameters.quantity("work", m_work));
    m_swing = robotik::require(parameters.quantity("swing", m_swing));
    m_base = p_mission.cell().robot().getJoints().requireRevolute("joint1");
    m_phase = Phase::Idle;
    m_since = robotik::Seconds{};
    m_parts_in = 0.0;
    m_parts_out = 0.0;
}

// -----------------------------------------------------------------------------
//! A fact the factory wrote in the beliefs; without a factory, no limit.
static double factoryFact(robotik::Beliefs const& p_beliefs,
                          std::string_view p_key)
{
    return p_beliefs.recall(p_key).value_or(robotik::Factory::UNLIMITED);
}

// -----------------------------------------------------------------------------
void StationScenario::act(robotik::RobotContext& p_context, robotik::Seconds /*p_dt*/)
{
    robotik::JointSet& joints = p_context.robot.getJoints();
    robotik::Radians const home = joints.getHome(m_base);
    robotik::Beliefs const& beliefs = p_context.beliefs;
    switch (m_phase)
    {
        // Consume a part exactly once, when the upstream station has one.
        case Phase::Idle:
            joints.moveTo(m_base, home + m_swing);
            if (factoryFact(beliefs, robotik::Factory::WAITING) >= 1.0)
            {
                m_phase = Phase::Working;
                m_since = p_context.time;
                m_parts_in += 1.0;
            }
            break;
        case Phase::Working:
        {
            // From the input side to the output side, at a steady pace.
            double const done = std::clamp(
                (p_context.time - m_since).value() / m_work.value(), 0.0, 1.0);
            joints.moveTo(m_base, home + m_swing * (1.0 - 2.0 * done));
            if (done >= 1.0)
            {
                m_phase = Phase::Blocked;
            }
            break;
        }
        // Keep the finished part until the downstream buffer has room.
        case Phase::Blocked:
            if (factoryFact(beliefs, robotik::Factory::ROOM) >= 1.0)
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
    p_metrics.set(robotik::Factory::PARTS_IN, m_parts_in);
    p_metrics.set(robotik::Factory::PARTS_OUT, m_parts_out);
}
