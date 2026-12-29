// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "DuckDriver.hpp"
#include "DuckPolicy.hpp"

#include "RobotIK/Robot/Joints.hpp"

#include <array>
#include <memory>
#include <string>

// ****************************************************************************
//! A Microduck walks by a learned policy (velstand, 14 servos).
//!
//! Setup lets the robot base move freely and disables gravity compensation. It
//! uses the learned controller physics interval, motor gains and rotor inertia.
//! The core then builds the physics with the objects in the room. All skills
//! reserve "body":
//! @li @c Stand holds the home posture for parameters.stand_duration.
//! @li @c Walk follows parameters.vx, vy and yaw_rate for
//! parameters.walk_duration. A panel can change the command during the run.
//! @li @c Forward and @c TurnLeft use fixed commands from
//! parameters.forward_speed, forward_duration, turn_rate and turn_duration.
//!
//! Metrics, from the ground truth of the trunk: duck.height_min (m),
//! duck.distance (m, path length in the plane, sway included) and
//! duck.displacement (m, from the start to now, in the plane).
// ****************************************************************************
class DuckScenario final: public DuckDriver
{
public:

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

    //! Steps the physics at the rate of the training, whatever the host
    //! rate; a slow frame does not pile up a lag never caught up.
    void advance(robotik::Simulation& p_simulation,
                 robotik::Seconds p_dt) override;
    [[nodiscard]] char const* getSource() const override
    {
        return "Policy in RobotIK (MuJoCo)";
    }
    [[nodiscard]] robotik::Length getHeight() const override
    {
        return robotik::Length(m_height);
    }
    //! Path length in the plane, sway included.
    [[nodiscard]] robotik::Length getDistance() const override
    {
        return robotik::Length(m_distance);
    }

private:

    void configurePhysics(robotik::SimulatedMission& p_mission,
                          DuckContract const& p_contract);
    void readCommands(robotik::ConfigNode const& p_parameters);

    std::unique_ptr<DuckPolicy> m_policy;
    //! Ground truth reference of the trunk: "<robot id>.trunk_base".
    std::string m_base;
    //! Head yaw joint, for the duck.head_yaw metric (rad).
    robotik::JointId m_head_yaw{};
    double m_head_yaw_now = 0.0;
    robotik::Seconds m_step{ 0.005 };

    //! Fixed commands of Forward and TurnLeft.
    robotik::PlanarVelocity m_forward{};
    robotik::PlanarVelocity m_turn{};

    //! Host time not yet simulated (s).
    double m_lag = 0.0;
    double m_height = 0.0;
    double m_height_min = 0.0;
    double m_distance = 0.0;
    double m_last_x = 0.0;
    double m_last_y = 0.0;
    //! Where the trunk started (m): the displacement is from there.
    double m_start_x = 0.0;
    double m_start_y = 0.0;
};
