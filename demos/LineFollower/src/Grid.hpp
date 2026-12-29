// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file
//! Drive a holonomic base (Mecanum or Kiwi wheels) on a floor grid of black
//! lines, one metre apart, to a crossing and a heading. The robot turns in
//! place, then follows its row to the column of the goal, then the column
//! to the row of the goal. A camera under the chassis keeps it on the line.
//!
//! @par Contract
//! The world has a robot @c base with a mobile base actuator @c drive
//! (any wheel layout: robotik::MobileBase) and a camera @c floor_camera. An optional robot @c arm
//! rides on the deck at home: it only follows the base (see the limits in
//! doc/case-studies/holonomic-grid.md). The scenario parameters @c column,
//! @c row (integers from -2 to 2) and @c heading_deg give the goal; a wrong
//! value is a load error. @ref GridScenario::aim changes the goal during a run;
//! the robot takes it at the next crossing.
// ****************************************************************************

#pragma once

#include "RobotIK/Robot/Mobility/WheelOdometry.hpp"
#include "RobotIK/Simulation/Package/ScenarioHooks.hpp"

#include "Compages/World/Entity.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

namespace robotik
{
class Camera;
class KinematicBase;
class MobileBase;
class RobotRuntime;
} // namespace robotik

class GridCamera;

// ****************************************************************************
//! Goal of the base: a crossing of the grid and a heading.
// ****************************************************************************
struct GridGoal
{
    //! Half the number of lines: indices go from -EXTENT to EXTENT.
    static constexpr int EXTENT = 2;

    int column = 0;             //!< Index along X; one cell is 1 m.
    int row = 0;                //!< Index along Y.
    robotik::Radians heading{}; //!< 0 faces +X, pi/2 faces +Y.
};

// ****************************************************************************
//! Scenario logic of the grid scenarios (grid_mecanum, grid_kiwi,
//! grid_mecanum_arm).
//!
//! Why: show that one controller drives two wheel layouts: it commands the
//! velocity of the base actuator (robotik::MobileBase, "drive" in the robot
//! file), which knows the wheels.
//! How: the cell moves the base (scenario physics.locomotion); at the
//! kinematic levels the logic gives its wheels wrong sizes at each run. It
//! corrects the odometry with the lines that a floor camera sees. The world
//! of grid_mecanum_arm fixes the arm on the deck (attach): the cell carries
//! it, the logic only measures that it stays there.
//! Limits: the wheel geometry is written in the URDF and in mobile.robot.yaml
//! of the pack robotik.robots.generic.holonomic; change both together.
//!
//! @code
//! { "grid_mecanum", makeGrid }   // in the plugin table (Plugin.cpp)
//! @endcode
// ****************************************************************************
class GridScenario final: public robotik::ScenarioHooks
{
public:

    //! What the base does now.
    enum class Phase
    {
        Turn,        //!< Turns in place to the goal heading.
        AlongRow,    //!< Follows its row to the column of the goal.
        AlongColumn, //!< Follows the column of the goal to its row.
        Done         //!< Stopped on the goal.
    };

    GridScenario();
    ~GridScenario() override;

    // -------------------------------------------------------------------------
    //! Asks for another goal. The base takes it when it stands on a crossing
    //! (at once when it is stopped or turning), so it never leaves the lines.
    //! A reset keeps the last goal asked.
    //! @param p_goal Indices from -EXTENT to EXTENT; others are clamped.
    // -------------------------------------------------------------------------
    void aim(GridGoal p_goal);

    void setup(robotik::SimulatedMission& p_mission) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void act(robotik::RobotContext& p_context, robotik::Seconds p_dt) override;
    void simulate(robotik::RoboticCell& p_cell, robotik::Seconds p_dt) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;
    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& p_context) const override;

    //! @return The goal the base drives to now.
    [[nodiscard]] GridGoal const& getGoal() const
    {
        return m_goal;
    }

    //! @return The goal asked by @ref aim and not taken yet.
    [[nodiscard]] std::optional<GridGoal> const& getNextGoal() const
    {
        return m_next;
    }

    //! @return What the base does now.
    [[nodiscard]] Phase getPhase() const
    {
        return m_phase;
    }

private:

    void localize(robotik::Seconds p_dt);
    void updatePhase(robotik::Pose const& p_pose, double p_angle);
    void driveToGoal(robotik::Pose const& p_pose, robotik::Radians p_yaw);

    //! Takes @ref m_next when the base stands on a crossing.
    void takeNextGoal(robotik::Pose const& p_pose);

    Phase m_phase = Phase::Turn;
    GridGoal m_goal{};
    std::optional<GridGoal> m_next;
    //! Y of the row the base follows in @ref Phase::AlongRow (m).
    double m_lane = 0;
    //! The wheels of the base, commanded as one velocity.
    robotik::MobileBase* m_drive = nullptr;
    std::unique_ptr<GridCamera> m_source;
    robotik::Camera* m_camera = nullptr;
    //! Wheels without slip; their true sizes change at each reset.
    robotik::KinematicBase* m_backend = nullptr;
    //! Where the base thinks it is: the wheels, then the lines.
    robotik::WheelOdometry m_odometry;
    std::uint64_t m_frame = 0;
    unsigned m_fixes = 0;
    //! Periods spent on the goal, slow.
    unsigned m_settled = 0;
    //! Largest distance between the estimated and the true base, m.
    double m_estimate_error = 0;
    robotik::RobotRuntime* m_base = nullptr;
    robotik::RobotRuntime* m_arm = nullptr;
    //! Marks of the goal on the floor: four sides of a square, heading tab.
    std::array<compages::world::Entity, 5> m_marks{};
    //! Goal last drawn by @ref simulate.
    std::optional<GridGoal> m_drawn;
    double m_cross = 0;
    double m_mount = 0;
    double m_mount_yaw = 0;
};

//! Create a controller and its simulation for one grid run.
std::unique_ptr<robotik::ScenarioHooks> makeGrid();
