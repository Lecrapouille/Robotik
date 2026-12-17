// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

// ****************************************************************************
//! @file PollenLogic.hpp
//! Runs RobotIK skills against Pollen's controller and simulated body.
//! @par Contract
//! Requires physics.backend external. Skills command an actuator; only the
//! transport and the metrics read simulation truth. Without a running
//! Pollen simulator the run fails at its first step (duck.connected = 0);
//! the panel can start the simulator, then a Replay connects.
// ****************************************************************************

#pragma once

#include "DuckDriver.hpp"
#include "PollenLink.hpp"

#include <chrono>
#include <string>
#include <sys/types.h>
#include <utility>
#include <vector>

// ****************************************************************************
//! Keeps Pollen's balance controller in charge while RobotIK chooses velocity
//! and head pose. A reset starts a new measurement interval at the duck's
//! current pose; it does not teleport or restart the external simulator.
//! The plugin calls advance once per host update; the body sample supplies
//! the mission clock, so the skills tick at most once per body sample.
//! @code
//! // Registered in the plugin, with physics.backend: external in the scenario.
//! { "pollen_drive", robotik::logic<PollenLogic>() }
//! @endcode
// ****************************************************************************
class PollenLogic final: public DuckDriver
{
public:

    ~PollenLogic() override;

    void setup(robotik::SimulatedMission& p_mission,
               robotik::SceneView* p_view) override;
    void reset(robotik::SimulatedMission& p_mission,
               robotik::Seed p_seed) override;
    void observe(robotik::SimulatedMission const& p_mission,
                 robotik::Seconds p_dt) override;
    void measure(robotik::SimulatedMission const& p_mission,
                 robotik::Metrics& p_metrics) const override;

    //! Reads one body sample, ticks RobotIK, then sends the actuator command.
    //! Reads at most 100 times per second of wall time: waits for the next
    //! slot only when called faster (headless host), never at the frame rate
    //! of the window. @p p_dt is not used, the pace is the one of Pollen.
    void advance(robotik::Simulation& p_simulation,
                 robotik::Seconds p_dt) override;
    //! Requests zero velocity and releases the sockets.
    void stop() noexcept override;
    [[nodiscard]] char const* getSource() const override
    {
        return "Pollen robotd (external backend)";
    }
    [[nodiscard]] robotik::Length getHeight() const override
    {
        return m_height;
    }
    //! Displacement in the plane, from the pose at the reset.
    [[nodiscard]] robotik::Length getDistance() const override
    {
        return m_displacement;
    }
    //! Sends robot.sound; fails when the link is down.
    robotik::Result<void> quack(std::string_view p_tag) override;
    [[nodiscard]] bool hasViewer() const override
    {
        return true;
    }
    //! Runs `<launcher> up` with DUCK_SIM_VIEWER=1 in its own session: the
    //! Pollen window outlives RobotIK. `up` first stops a running Pollen
    //! simulator, so a connected run loses its link.
    robotik::Result<void> openViewer() override;
    [[nodiscard]] std::string pollViewer() override;

private:

    void receive(robotik::SimulatedMission& p_mission,
                 PollenLink::Sample const& p_sample);
    void loseLink(robotik::Simulation& p_simulation, std::string p_error);

    PollenLink m_link;
    std::string m_robot;
    std::string m_socket;
    //! duck-sim script, and the log of its last start.
    std::string m_launcher;
    std::string m_launch_log;
    //! Process of `duck-sim up`, or -1; its exit status once it ended.
    pid_t m_launch = -1;
    int m_launch_status = -1;
    unsigned short m_port = 7801;
    //! The failed link was already published by a step.
    bool m_published = false;
    //! Names and wire indexes found once, before the control loop.
    std::vector<std::pair<std::string, std::size_t>> m_joints;
    //! Wall time of the last read: transport pacing, never a decision.
    std::chrono::steady_clock::time_point m_last_read{};
    robotik::Seconds m_origin{};
    robotik::Seconds m_last{};
    robotik::Vector3 m_start{};
    robotik::Length m_height{};
    robotik::Length m_min_height{};
    robotik::Length m_displacement{};
};
