// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Escort.hpp
//! Accompany a registered visitor along a configured route in the hall.
//! @par Contract
//! Decisions use beliefs and estimated localization. A kinematic backend
//! mocks a mobile platform; it provides no walking or collision dynamics.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Skills/Skill.hpp"
#include "RobotIK/Hal/RobotBackend.hpp"
#include "RobotIK/Robot/Actuators.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <map>
#include <string>
#include <vector>

namespace reception
{

//! The registered visitor and the room, captured before accompaniment.
struct Visit
{
    std::string person;
    std::string room;
};

// ****************************************************************************
//! A simulated mobile platform commanded in the world X/Y plane.
//! The scheduler reserves its resource. A fault clears its command.
//! @code
//! auto& base = runtime.addActuator<reception::PlanarBase>("navigation");
//! base.drive(robotik::LinearVelocity(0.2), robotik::LinearVelocity(0.0));
//! @endcode
// ****************************************************************************
class PlanarBase final: public robotik::Actuator
{
public:

    explicit PlanarBase(std::string p_name);
    void drive(robotik::LinearVelocity p_x, robotik::LinearVelocity p_y);
    [[nodiscard]] robotik::Result<void> bind(robotik::Robot& p_robot) override;
    void disable(robotik::Robot& p_robot) noexcept override;
    [[nodiscard]] robotik::LinearVelocity getX() const;
    [[nodiscard]] robotik::LinearVelocity getY() const;

private:

    robotik::ResourceManager const* m_resources = nullptr;
    robotik::ResourceId m_resource = robotik::NO_RESOURCE;
    robotik::LinearVelocity m_x{ 0.0 };
    robotik::LinearVelocity m_y{ 0.0 };
};

// ****************************************************************************
//! Moves the base without dynamics and makes joint position commands exact.
//! Only accompaniment scenarios install this backend. The platform keeps its
//! orientation and height. Routes must avoid obstacles; contacts are not modeled.
//! @code
//! runtime.connect(std::make_unique<reception::PlanarBackend>(base));
//! @endcode
// ****************************************************************************
class PlanarBackend final: public robotik::RobotBackend
{
public:

    explicit PlanarBackend(PlanarBase& p_base);
    void attach(robotik::RobotIo& p_robot) override;
    void reset(robotik::RobotIo& p_robot) override;
    void write(robotik::RobotIo& p_robot, robotik::Seconds p_dt) noexcept override;
    void read(robotik::RobotIo& /*p_robot*/) noexcept override
    {
        // Measured in write: the model moves the robot there.
    }

private:

    PlanarBase& m_base;
};

// ****************************************************************************
//! Follows a route and waits when the visitor falls behind or is no longer seen.
//! It captures the registered visitor once, so another visitor cannot replace it.
//! Success requires both robot and visitor near the destination. A lost visitor
//! ends the skill after a timeout, with the platform stopped. Return mode follows
//! the configured route to the desk without a visitor.
//! @code
//! skills.add<reception::EscortSkill>(guide, visit, settings, false);
//! @endcode
// ****************************************************************************
class EscortSkill final: public robotik::Skill
{
public:

    struct Settings
    {
        std::map<std::string, std::vector<robotik::Pose>> routes;
        std::vector<robotik::Pose> return_path;
        robotik::LinearVelocity speed{ 0.6 };
        robotik::Length stop_distance{ 2.2 };
        robotik::Length resume_distance{ 1.7 };
        robotik::Length arrival_distance{ 1.4 };
        robotik::Length tolerance{ 0.08 };
        robotik::Seconds fresh_for{ 0.5 };
        robotik::Seconds lost_timeout{ 4.0 };
    };

    EscortSkill(Visit const& p_visit,
                Settings const& p_settings,
                bool p_return);
    void reset() override;
    robotik::Status tick(robotik::RobotContext& p_context,
                         robotik::Seconds p_dt) override;
    void cancel(robotik::RobotContext& p_context) override;
    [[nodiscard]] bool isWaiting() const;
    [[nodiscard]] robotik::Seconds getWaitTime() const;

private:

    Visit const& m_visit;
    Settings const& m_settings;
    bool m_return;
    std::string m_person;
    std::vector<robotik::Pose> const* m_path = nullptr;
    std::size_t m_waypoint = 0;
    bool m_waiting = false;
    robotik::Seconds m_wait_time{ 0.0 };
    robotik::Seconds m_unseen_since{ -1.0 };
};

//! Reads finite positive limits and non-empty routes from scenario parameters.
[[nodiscard]] robotik::Result<EscortSkill::Settings>
readEscortSettings(robotik::ConfigNode const& p_node);

} // namespace reception
