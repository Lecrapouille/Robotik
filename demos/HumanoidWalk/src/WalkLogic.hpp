// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#pragma once

#include "WalkPolicy.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

// ****************************************************************************
//! A humanoid walks by a learned policy (LimX HU_D04_01).
//!
//! Setup connects a robot whose base can move freely. Gravity compensation is
//! disabled because the learned controller was trained that way. Each joint
//! receives the controller motor gains. Both skills reserve the "body"
//! resource:
//! @li @c Stand keeps the default posture for parameters.stand_duration.
//! @li @c Walk follows parameters.vx, vy and yaw_rate for
//! parameters.walk_duration.
//!
//! The learned controller and its settings, walk.onnx and walk.yaml, are stored
//! beside the URDF robot model. Measurements use the actual base position:
//! @li humanoid.height_min: lowest height in metres.
//! @li humanoid.distance: horizontal path length in metres.
//! @li humanoid.turns: total heading change, in turns.
//! @li humanoid.radius: mean distance from the path centre, in metres.
//! @li humanoid.commanded_radius: requested radius, vx / yaw_rate, in metres.
// ****************************************************************************
class WalkLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* p_view) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

    //! Command of the Walk skill: forward (m/s), lateral (m/s), yaw
    //! rate (rad/s). Starts from the scenario parameters; a panel may change it
    //! while the robot walks.
    [[nodiscard]] robotik::PlanarVelocity& command()
    {
        return m_command;
    }

    //! Base link height now (m), ground truth.
    [[nodiscard]] double height() const
    {
        return m_height;
    }
    [[nodiscard]] double distance() const
    {
        return m_distance;
    }
    [[nodiscard]] double turns() const;
    [[nodiscard]] double radius() const;
    [[nodiscard]] double commandedRadius() const;

    //! Physics interval used by the driver. Advance at this interval so the
    //! learned controller runs after exactly decimation physics steps.
    [[nodiscard]] static robotik::Seconds physicsStep();

private:

    std::unique_ptr<WalkPolicy> m_policy;
    //! Ground truth reference of the base link: "<robot id>.base_link".
    std::string m_base;
    void paintGround(robotik::SceneView& p_view);

    robotik::SkillId m_walk = robotik::NO_SKILL;
    robotik::PlanarVelocity m_command{};

    // Episode statistics.
    double m_height = 0.0;
    double m_height_min = 0.0;
    double m_distance = 0.0;
    double m_yaw_turned = 0.0;
    double m_last_x = 0.0;
    double m_last_y = 0.0;
    double m_last_yaw = 0.0;
    double m_next_sample = 0.0;
    //! Positions while walking, to fit the circle at the end.
    std::vector<std::array<double, 2>> m_path;
};
