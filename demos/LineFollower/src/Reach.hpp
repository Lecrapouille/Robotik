// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Reach.hpp
//! Scenario logic of grid_reach: the arm on the Mecanum base puts its tool
//! on a target that the arm alone cannot reach; base and arm move together.
//!
//! @par Contract
//! - Promises: @c act allocates nothing (robotik::MobileManipulator::track).
//! - Expects: the world grid_mecanum_arm: a robot @c base with a
//!   @c drive mobile base and a robot @c arm fixed on its deck.
//! - Errors: a missing robot or actuator throws in setup.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Robot/LinkRef.hpp"
#include "RobotIK/Robot/Mobility/MobileManipulator.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include "Compages/World/Entity.hpp"

#include <optional>
#include <vector>

namespace robotik
{
class MobileBase;
class RobotRuntime;
} // namespace robotik

// ****************************************************************************
//! Brings the tool of the arm to a target with the whole body.
//!
//! Why: show robotik::MobileManipulator on a simulated robot, at the three
//! levels of physics.locomotion. How: at each period the logic gives the
//! estimated base pose and the measured arm joints to the solver, then
//! commands the base velocity (MobileBase::drive) and moves a position
//! target of each joint by its speed (JointSet::moveTo). The target is the start pose of the tool, moved by the
//! scenario parameters @c reach_x, @c reach_y, @c reach_z (m, world axes)
//! and turned by @c reach_yaw_deg about the world Z.
//! Limits: no obstacle; the base is localized by the scenario
//! (localization: truth).
//!
//! @code
//! { "grid_reach", robotik::logic<ReachScenario>() }   // Plugin.cpp
//! @endcode
// ****************************************************************************
class ReachScenario final: public robotik::ScenarioHooks
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override;

private:

    robotik::RobotRuntime* m_base = nullptr;
    robotik::RobotRuntime* m_arm = nullptr;
    robotik::MobileBase* m_drive = nullptr;
    //! Built at reset, when the arm stands on the deck.
    std::optional<robotik::MobileManipulator> m_body;
    std::size_t m_tool = 0;
    robotik::LinkRef m_tool_link;
    //! Model index (q and v) of each arm joint, in JointSet order.
    std::vector<int> m_q_index;
    std::vector<int> m_v_index;
    //! Arm joint values in model order, filled at each period.
    std::vector<double> m_q;
    //! Position targets of the arm joints (JointSet order): the integral of
    //! the commanded speeds.
    std::vector<double> m_reference;
    robotik::Pose m_target;
    compages::world::Entity m_mark;
    //! Periods spent on the target, slow.
    unsigned m_settled = 0;
    //! True tool to target, at the last observe.
    double m_distance = 0;
    double m_angle = 0;
    //! Farthest the base went from its start (m): the arm alone is too short.
    double m_base_travel = 0;
    robotik::Vector3 m_base_start;
};
